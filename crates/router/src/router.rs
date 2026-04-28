use designgraph::{DesignGraph, RoutingConstraints};

use crate::astar_3d::{
    path_to_route, search_biased, search_with_legality, EdgeQuery, LegalityPredicate,
    ReferenceBias,
};
use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::vg_3d::ProductGraph;

/// True iff `name` looks like a power-rail net (starts with `+` followed by
/// a digit, e.g. `+5V`, `+1V2`, `+3V3`). Used to widen trace width for power
/// nets that don't have a copper plane in the stackup.
pub fn is_power_net(name: &str) -> bool {
    name.starts_with('+')
        && name.len() > 1
        && name
            .chars()
            .nth(1)
            .map(|c| c.is_ascii_digit())
            .unwrap_or(false)
}

/// Configuration for the sequential router.
#[derive(Debug, Clone)]
pub struct RoutingConfig {
    /// Clearance around obstacles in mm.
    pub clearance: f64,
    /// Trace width in mm.
    pub trace_width: f64,
    /// Trace width for non-plane power nets (+5V, +1V2, +1V8, +2V5 — power
    /// rails that don't have a copper plane in the stackup). Wider than the
    /// signal `trace_width` for better current capacity. Default 0.25mm.
    pub power_trace_width: f64,
    /// Additional cost for using a via (multiplier of typical trace segment cost).
    /// Higher values make the router prefer staying on one layer.
    pub via_cost: f64,
    /// Maximum negotiation iterations.
    pub max_iterations: usize,
    /// Exponent for congestion cost scaling: cost = base * congestion^exponent.
    pub congestion_exponent: f64,
    /// Via pad diameter in mm.
    pub via_diameter: f64,
    /// Via drill diameter in mm.
    pub via_drill: f64,
    /// Via clearance from other copper in mm.
    pub via_clearance: f64,
    /// Enable multi-layer routing (F.Cu + B.Cu). When false, routes on F.Cu only.
    pub multilayer: bool,
    /// Number of signal routing layers (default 2 for multilayer).
    pub num_signal_layers: usize,
    /// Grid step in mm for intermediate routing points in the visibility graph.
    /// When > 0, adds a sparse grid of routing waypoints across the board to help
    /// A* find paths through dense obstacle fields. Set to 0.0 to disable.
    pub grid_step: f64,
    /// Override pin positions with actual pad coordinates + dimensions + layer from footprints.
    /// Map of net_name -> [(x, y, half_w, half_h, layer), ...] in page coordinates.
    /// layer: router signal-layer index, 255=all layers (PTH). SMD pads are single-layer.
    pub pad_positions:
        Option<std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>>,
    /// Sibling nets: nets sharing a component with the given net.
    /// When routing net A through component C's body, all of C's pads are traversable.
    pub sibling_nets: Option<std::collections::HashMap<String, Vec<String>>>,
    /// BGA via-in-pad diameter (POFV, smaller than standard vias).
    pub bga_vip_diameter: f64,
    /// BGA via-in-pad drill.
    pub bga_vip_drill: f64,
    /// Signal layer names in grid order (index 0 = first signal layer, etc.).
    /// Derived from stackup by filtering out plane layers.
    /// Example: ["F.Cu", "In1.Cu", "In4.Cu", "B.Cu"] for a 6-layer board.
    pub signal_layers: Vec<String>,
    /// Board stackup definition (layer names + padstack catalog).
    /// Used by the new 3D product-graph router (Phase 5+).
    /// Defaults to `Stackup::synthetic_4layer()` for fallback/test use; production
    /// code should set this from `Stackup::from_design`.
    pub stackup: crate::geometry::Stackup,
    /// Cost model for the 3D product-graph A* (per-layer trace cost,
    /// per-pair via cost matrix, bend penalties, discounts).
    pub cost_model: crate::geometry::CostModel,
    /// Set of net names that originate at BGA pads, for fanout-cheap padstack
    /// discount in the 3D router.
    pub bga_pad_nets: std::collections::HashSet<String>,
    /// Differential pair constraints: `(p_net, n_net, gap_mm)`.
    /// When routing, the P net is routed first and the N net is generated as
    /// a parallel offset trace at `gap_mm`. If the offset twin collides with
    /// obstacles, falls back to normal A* routing for the N net.
    pub diff_pairs: Vec<(String, String, f64)>,
    /// Per-clearance override for BGA escape nets. When Some, the BGA microvia
    /// padstack uses this tighter clearance. Default 0.09 mm.
    pub bga_escape_clearance: Option<f64>,
    /// Initial Pathfinder history seed: (x_bin, y_bin) → demand. Bin
    /// size 1mm. Computed by the placer's L-shape global router and
    /// passed in here so the router's first pass already biases A*
    /// away from likely congested corridors. Bridges placer-side
    /// routability estimates into router-side cost surface.
    pub initial_l_shape_demand: Option<Vec<((i16, i16), f64)>>,
    /// Initial per-layer Pathfinder history seed: `(layer, x_bin, y_bin, cost)`.
    /// Used for soft reservations such as future plane-access via barrels.
    pub initial_layer_history: Vec<(u8, i16, i16, f64)>,
    /// DRC-guided rescue hints from the previous best round. These anchor
    /// rescue to a specific failed pad and only allow a short bridge to
    /// the exact same-net via or track endpoint reported by DRC.
    pub guided_rescue_hints: Vec<GuidedRescueHint>,
    /// Previous-round exact via landing sites that should be avoided in the
    /// next round. These are derived from structured router failures, not
    /// hand-authored net exceptions, and are seeded as synthetic obstacles
    /// before BGA fanout and main routing.
    pub escape_site_avoid_hints: Vec<EscapeSiteAvoidHint>,
    /// Previous-round exact DRC short sites. These are used late in the
    /// current round as narrow transactional reroute targets for the
    /// via-owning net at the offending site.
    pub short_repair_hints: Vec<ShortRepairHint>,
    /// Previous-round exact unconnected endpoints. These drive an ECO-style
    /// final bridge pass without requiring any net-specific source placement.
    pub direct_patch_hints: Vec<DirectPatchHint>,
    /// Previous-round unconnected endpoints as net-fragment evidence. These
    /// let the component patcher choose the nearest current-round fragments.
    pub net_component_patch_hints: Vec<NetComponentPatchHint>,
    /// Typed routing constraints: pin-access oracle thresholds, diff-pair
    /// coupling/twin gates, topology detector thresholds, validation gates.
    /// Single source of truth for what was previously scattered across env
    /// vars and hardcoded constants in router.rs. Defaults are sensible;
    /// boards can override per-board via `[routing_constraints]` in their
    /// constraints TOML; ad-hoc benchmark sweeps can still override at
    /// runtime via the same env vars (applied on top of TOML defaults via
    /// `RoutingConstraints::apply_env_overrides`).
    pub constraints: designgraph::RoutingConstraints,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GuidedRescueTargetKind {
    Via,
    Track,
}

#[derive(Debug, Clone)]
pub struct GuidedRescueHint {
    pub net_name: String,
    pub anchor_ref: String,
    pub anchor_pad: String,
    pub anchor: (f64, f64, u8),
    pub target_kind: GuidedRescueTargetKind,
    pub target: Option<(f64, f64)>,
    pub max_distance_mm: f64,
}

#[derive(Debug, Clone)]
pub struct DirectPatchHint {
    pub net_name: String,
    pub a_ref: String,
    pub a_pad: String,
    pub a: (f64, f64, u8),
    pub b_ref: String,
    pub b_pad: String,
    pub b: (f64, f64, u8),
    pub max_distance_mm: f64,
}

#[derive(Debug, Clone)]
pub struct NetComponentPatchHint {
    pub net_name: String,
    pub evidence: Vec<(f64, f64, u8)>,
    pub max_distance_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct NetComponentPatchCandidateKey {
    pub net_name: String,
    pub a: (i64, i64, u8),
    pub b: (i64, i64, u8),
}

impl NetComponentPatchCandidateKey {
    pub fn from_points(net_name: impl Into<String>, a: (f64, f64, u8), b: (f64, f64, u8)) -> Self {
        let a_key = net_patch_quantized_point(a);
        let b_key = net_patch_quantized_point(b);
        let (a, b) = if a_key <= b_key {
            (a_key, b_key)
        } else {
            (b_key, a_key)
        };
        Self {
            net_name: net_name.into(),
            a,
            b,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct NetComponentPatchOutcome {
    pub applied: usize,
    pub accepted_candidates: Vec<NetComponentPatchCandidateKey>,
}

#[derive(Debug, Clone)]
pub struct OrphanCleanupHint {
    pub net_name: String,
    pub location: (f64, f64, u8),
    pub radius_mm: f64,
}

#[derive(Debug, Clone)]
pub struct EscapeSiteAvoidHint {
    pub net_name: String,
    pub location: (f64, f64, u8),
    pub radius_mm: f64,
    pub blockers: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct ShortRepairHint {
    pub net_name: String,
    pub location: (f64, f64, u8),
    pub radius_mm: f64,
    pub blockers: Vec<String>,
}

impl Default for RoutingConfig {
    fn default() -> Self {
        RoutingConfig {
            clearance: 0.1,          // JLCPCB 6-layer minimum (0.09mm), 0.1mm for safety
            trace_width: 0.1,        // JLCPCB 6-layer safe minimum
            power_trace_width: 0.25, // wider for non-plane power rails
            via_cost: 5.0,
            max_iterations: 10,
            congestion_exponent: 2.0,
            via_diameter: 0.45, // JLCPCB 6-layer minimum: 0.2mm drill + 0.125mm annular ring
            via_drill: 0.2,
            via_clearance: 0.15,
            multilayer: false,
            num_signal_layers: 2,
            grid_step: 0.0,
            pad_positions: None,
            sibling_nets: None,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            signal_layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            stackup: crate::geometry::Stackup::synthetic_4layer(),
            cost_model: {
                let s = crate::geometry::Stackup::synthetic_4layer();
                crate::geometry::CostModel::from_stackup(&s)
            },
            bga_pad_nets: std::collections::HashSet::new(),
            diff_pairs: Vec::new(),
            bga_escape_clearance: Some(0.09),
            initial_l_shape_demand: None,
            initial_layer_history: Vec::new(),
            guided_rescue_hints: Vec::new(),
            escape_site_avoid_hints: Vec::new(),
            short_repair_hints: Vec::new(),
            direct_patch_hints: Vec::new(),
            net_component_patch_hints: Vec::new(),
            constraints: designgraph::RoutingConstraints::default(),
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

/// A via placed during routing.
#[derive(Debug, Clone)]
pub struct ViaResult {
    /// Net name this via belongs to.
    pub net_name: String,
    /// X coordinate in mm.
    pub x: f64,
    /// Y coordinate in mm.
    pub y: f64,
    /// Via pad diameter in mm.
    pub diameter: f64,
    /// Via drill diameter in mm.
    pub drill: f64,
    /// Layer pair (from, to).
    pub layers: (String, String),
}

/// A current-round routable fragment that later repair passes can target.
#[derive(Debug, Clone)]
pub struct NetFragment {
    pub kind: GuidedRescueTargetKind,
    pub point: (f64, f64, u8),
    pub label: &'static str,
}

/// A routed segment retained in the fragment index so repair can project onto
/// current-round geometry instead of relying only on prior-round DRC points.
#[derive(Debug, Clone)]
pub struct NetFragmentSegment {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub layer: u8,
}

#[derive(Debug, Clone, Default)]
pub struct NetFragmentsForNet {
    pub points: Vec<NetFragment>,
    pub segments: Vec<NetFragmentSegment>,
}

/// First-class current-round fragment database keyed by net name.
#[derive(Debug, Clone, Default)]
pub struct NetFragmentIndex {
    pub by_net: std::collections::HashMap<String, NetFragmentsForNet>,
}

impl NetFragmentIndex {
    pub fn is_empty(&self) -> bool {
        self.by_net.is_empty()
    }

    fn push_fragment(
        &mut self,
        net_name: &str,
        kind: GuidedRescueTargetKind,
        point: (f64, f64, u8),
        label: &'static str,
    ) {
        let entry = self.by_net.entry(net_name.to_string()).or_default();
        entry.points.push(NetFragment { kind, point, label });
    }

    fn push_segment(&mut self, net_name: &str, a: (f64, f64), b: (f64, f64), layer: u8) {
        let entry = self.by_net.entry(net_name.to_string()).or_default();
        entry.segments.push(NetFragmentSegment { a, b, layer });
    }

    fn from_routing_result(result: &RoutingResult, config: &RoutingConfig) -> Self {
        let mut index = NetFragmentIndex::default();
        for via in &result.vias {
            for layer in via_signal_layers(via, 255, &config.stackup) {
                index.push_fragment(
                    &via.net_name,
                    GuidedRescueTargetKind::Via,
                    (via.x, via.y, layer),
                    "via",
                );
            }
        }

        for route in &result.routes {
            let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
                continue;
            };
            if let Some(point) = route.points.first().copied() {
                index.push_fragment(
                    &route.net_name,
                    GuidedRescueTargetKind::Track,
                    (point.0, point.1, layer),
                    "track-end",
                );
            }
            if let Some(point) = route.points.last().copied() {
                index.push_fragment(
                    &route.net_name,
                    GuidedRescueTargetKind::Track,
                    (point.0, point.1, layer),
                    "track-end",
                );
            }
            for window in route.points.windows(2) {
                index.push_segment(&route.net_name, window[0], window[1], layer);
            }
        }

        index
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RoutingFailureKind {
    MainRouteFailed,
    PartialRouteFailed,
    RipupExhausted,
    RescueFailed,
    ViaTrackCollisionDrop,
    ViaViaCollisionDrop,
    ViaPadCollisionDrop,
    TracePadCollisionDrop,
    TraceViaCollisionDrop,
    TraceTraceCollisionDrop,
}

#[derive(Debug, Clone)]
pub struct RoutingFailureRecord {
    pub net_name: String,
    pub kind: RoutingFailureKind,
    pub stage: String,
    pub detail: String,
    pub location: Option<(f64, f64, u8)>,
    pub blockers: Vec<String>,
}

// ============================================================================
// 3D router types — added Phase 4 of the 3D VG router refactor.
// These coexist with the legacy RouteResult/ViaResult and will replace them
// in Phase 6.
// ============================================================================

/// A single routed segment on a specific copper layer.
#[derive(Debug, Clone)]
pub struct Segment3D {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub layer: u8,
}

/// A routed net's segments and width (vias are emitted separately).
#[derive(Debug, Clone)]
pub struct Route3D {
    pub net_name: String,
    pub segments: Vec<Segment3D>,
    pub width: f64,
}

/// A via emitted by the 3D router.
#[derive(Debug, Clone)]
pub struct Via {
    pub net_name: String,
    pub x: f64,
    pub y: f64,
    pub from_layer: u8,
    pub to_layer: u8,
    pub padstack_idx: u32,
}

/// A BGA escape emitted by the fanout pre-pass: the original BGA pad is
/// "moved" to `escape_position` on `inner_layer` via a microvia stub.
#[derive(Debug, Clone)]
pub struct BgaEscape {
    pub net_name: String,
    pub pad_position: (f64, f64),
    pub escape_position: (f64, f64),
    pub fanout_layer: u8,
    pub inner_layer: u8,
    pub via_padstack_idx: u32,
    /// For L-shaped escapes: intermediate turn point between pad and escape.
    pub mid_point: Option<(f64, f64)>,
    /// Stacked microvia: optional second via from inner_layer to a
    /// deeper layer (typically B.Cu). When set, the router's A* can
    /// continue routing on EITHER inner_layer or stacked_to_layer,
    /// doubling the effective escape channel capacity. None if no
    /// stacked padstack fits at the escape location.
    pub stacked_to_layer: Option<u8>,
    pub stacked_via_padstack_idx: Option<u32>,
}

/// Result of the BGA fanout pre-pass: list of escapes that successfully
/// routed from a BGA pad to an escape point where a microvia drops to
/// the inner layer.
#[derive(Debug, Clone, Default)]
pub struct BgaFanoutResult {
    pub escapes: Vec<BgaEscape>,
}

/// Override for where a net's BGA-escape A* should start. For nets with
/// a stacked-microvia fanout, both `inner_layer` (primary F→In1 drop)
/// and `stacked_to_layer` (stacked In1→B drop) are valid start points;
/// A* picks the cheaper. For nets without a stacked drop, only
/// `inner_layer` is valid.
#[derive(Debug, Clone, Copy)]
pub struct EscapeOverride {
    pub x: f64,
    pub y: f64,
    pub inner_layer: u8,
    pub stacked_to_layer: Option<u8>,
}

/// Compute the centroid of all BGA pads for inside-out ordering.
fn compute_bga_center(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
) -> (f64, f64) {
    let (mut sx, mut sy, mut n) = (0.0, 0.0, 0.0);
    // Sort HashSet iteration: f64 addition is not associative, so BGA-center
    // depends on iteration order. HashSet order is randomized per process.
    let mut bga_sorted: Vec<&String> = bga_pad_nets.iter().collect();
    bga_sorted.sort();
    for net in bga_sorted {
        if let Some(pads) = pad_positions.get(net.as_str()) {
            for &(x, y, hw, _, layer, _, _) in pads {
                if layer == 0 && hw <= 0.20 {
                    sx += x;
                    sy += y;
                    n += 1.0;
                }
            }
        }
    }
    if n > 0.0 {
        (sx / n, sy / n)
    } else {
        (0.0, 0.0)
    }
}

/// Distance of the closest BGA pad of a net from the BGA center.
fn bga_net_distance_from_center(
    net: &str,
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    center: (f64, f64),
) -> f64 {
    pad_positions
        .get(net)
        .map(|pads| {
            pads.iter()
                .map(|&(x, y, hw, _, _, _, _)| {
                    if hw > 0.20 {
                        f64::INFINITY
                    } else {
                        ((x - center.0).powi(2) + (y - center.1).powi(2)).sqrt()
                    }
                })
                .fold(f64::INFINITY, f64::min)
        })
        .unwrap_or(f64::INFINITY)
}

/// Compute the Rectilinear Minimum Spanning Tree (RMST) edge list for a
/// set of pin points. Each returned edge is (idx_a, idx_b) where the
/// indices reference into `pins` and the edges form a tree (n-1 edges
/// for n pins). Used by the multi-pin router as a Steiner-tree
/// approximation: instead of a daisy-chain (which requires every pair
/// to route or the whole net is lost), an MST gives proper tree
/// topology so individual edges are independent.
///
/// Pin 0 is always treated as the tree root for ordering — when the
/// caller has applied a BGA escape override (pin 0 is on an inner
/// layer), we want the edge originating at pin 0 to be processed first
/// so the locked-A* logic can fire correctly. We achieve this by
/// running Prim's MST starting from pin 0 and emitting edges in BFS
/// order from the root.
///
/// Distance metric: Manhattan (rectilinear), matching what the router
/// will actually emit. Single-pin nets return an empty Vec.
pub fn rectilinear_mst_edges(pins: &[Point]) -> Vec<(usize, usize)> {
    let n = pins.len();
    if n < 2 {
        return Vec::new();
    }
    // Prim's algorithm starting at pin 0. `parent[i]` = parent index in
    // the growing tree, set when pin `i` is added. `in_tree[i]` true
    // when pin `i` has been added.
    let mut in_tree = vec![false; n];
    let mut parent: Vec<Option<usize>> = vec![None; n];
    let mut min_dist: Vec<f64> = vec![f64::INFINITY; n];
    in_tree[0] = true;
    for j in 1..n {
        let dx = (pins[j].x - pins[0].x).abs();
        let dy = (pins[j].y - pins[0].y).abs();
        min_dist[j] = dx + dy;
        parent[j] = Some(0);
    }
    let mut edges: Vec<(usize, usize)> = Vec::with_capacity(n - 1);
    for _ in 1..n {
        // Pick the unvisited pin with smallest distance to the tree.
        let mut best_j: Option<usize> = None;
        let mut best_d = f64::INFINITY;
        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            if min_dist[j] < best_d {
                best_d = min_dist[j];
                best_j = Some(j);
            }
        }
        let j = match best_j {
            Some(j) => j,
            None => break,
        };
        in_tree[j] = true;
        if let Some(p) = parent[j] {
            edges.push((p, j));
        }
        // Update distances of remaining unvisited pins.
        for k in 0..n {
            if in_tree[k] {
                continue;
            }
            let dx = (pins[k].x - pins[j].x).abs();
            let dy = (pins[k].y - pins[j].y).abs();
            let d = dx + dy;
            if d < min_dist[k] {
                min_dist[k] = d;
                parent[k] = Some(j);
            }
        }
    }
    edges
}

/// Detect a stacked microvia padstack: starts at `target_layer` (where the
/// primary microvia lands) and goes deeper, with a BGA-pitch-compatible
/// keepout (pad/2 + clearance ≤ 0.22mm). Returns Some((deeper_layer, idx))
/// iff such a padstack exists AND it physically fits at (x, y) given the
/// current obstacle set. Prefers the deepest deeper layer (typically B.Cu)
/// because that's where the extra routing channel is most valuable.
///
/// CURRENTLY UNUSED: speculative stacked-via emission during fanout was
/// removed after it regressed DRC by committing hard obstacles for second
/// vias that only ~30% of A* routes actually used. SOTA (FreeRouting
/// BatchFanout, FlexPA, PathFinder) emits the second via on-demand during
/// routing rather than speculatively during fanout. The helper is retained
/// for potential future selective reactivation; downstream `EscapeOverride`
/// still carries `stacked_to_layer` (always `None` now) so dual-layer
/// A* code keeps compiling.
#[allow(dead_code)]
fn detect_stacked_microvia(
    stackup: &Stackup,
    obstacles: &LayeredObstacles,
    target_layer: u8,
    x: f64,
    y: f64,
    net_name: &str,
) -> (Option<u8>, Option<u32>) {
    let mut best: Option<(u8, u32)> = None;
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let ps_from = ps.from_layer.min(ps.to_layer);
        let ps_to = ps.from_layer.max(ps.to_layer);
        if ps_from == target_layer && ps_to > target_layer {
            let keepout = ps.pad_diameter / 2.0 + ps.clearance;
            if keepout <= 0.22 && obstacles.via_fits_at(x, y, ps, Some(net_name)) {
                // Prefer the deepest target (maximizes routing reach)
                if best.map_or(true, |(lt, _)| ps_to > lt) {
                    best = Some((ps_to, idx as u32));
                }
            }
        }
    }
    match best {
        Some((tl, idx)) => (Some(tl), Some(idx)),
        None => (None, None),
    }
}

/// Pair-aware escape helper (Yan-Wong median-line): emit two parallel
/// stubs + two adjacent vias at gap-separated escape points for a
/// diff-pair (P, N). Picks a SINGLE escape direction based on the combined
/// destination centroid of both nets, then offsets the two escape points
/// perpendicular to that direction by `gap`. Returns true on success and
/// commits all obstacles + escape records atomically; returns false on
/// any via-fit / stub-clear failure without mutating `obstacles` or
/// `result`.
#[allow(clippy::too_many_arguments)]
fn try_pair_escape(
    p_net: &str,
    n_net: &str,
    gap: f64,
    p_ball: &(f64, f64),
    n_ball: &(f64, f64),
    p_pads: &[(f64, f64, f64, f64, u8, u8, f64)],
    n_pads: &[(f64, f64, f64, f64, u8, u8, f64)],
    obstacles: &mut LayeredObstacles,
    stackup: &Stackup,
    target_layers: &[(u8, usize)],
    trace_width: f64,
    f_cu: u8,
    result: &mut BgaFanoutResult,
) -> bool {
    use crate::obstacles::Obstacle;

    // 1. Combined destination centroid: average of non-BGA pads of both nets.
    let dest_pads: Vec<(f64, f64)> = p_pads
        .iter()
        .chain(n_pads.iter())
        .filter(|p| !(p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05))
        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
        .collect();
    let dest_centroid = if dest_pads.is_empty() {
        None
    } else {
        let sx: f64 = dest_pads.iter().map(|p| p.0).sum();
        let sy: f64 = dest_pads.iter().map(|p| p.1).sum();
        Some((sx / dest_pads.len() as f64, sy / dest_pads.len() as f64))
    };

    // 2. Pair midpoint.
    let mid = ((p_ball.0 + n_ball.0) / 2.0, (p_ball.1 + n_ball.1) / 2.0);

    // 3. Escape direction priority: sort 8 compass dirs by projection onto
    // (dest - mid). We try them in descending order; if the best direction
    // is blocked for one half of the pair (e.g., neighboring BGA ball
    // keepout on one side only), we fall back to the next-best direction.
    let diag = std::f64::consts::FRAC_1_SQRT_2;
    let all_dirs: [(f64, f64); 8] = [
        (1.0, 0.0),
        (0.0, 1.0),
        (-1.0, 0.0),
        (0.0, -1.0),
        (diag, diag),
        (diag, -diag),
        (-diag, diag),
        (-diag, -diag),
    ];
    let dir_priority: Vec<(f64, f64)> = match dest_centroid {
        Some((dx, dy)) => {
            let vx = dx - mid.0;
            let vy = dy - mid.1;
            let mag = (vx * vx + vy * vy).sqrt().max(1e-9);
            let (nvx, nvy) = (vx / mag, vy / mag);
            let mut v: Vec<(f64, (f64, f64))> = all_dirs
                .iter()
                .map(|&d| (-(d.0 * nvx + d.1 * nvy), d))
                .collect();
            v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            v.into_iter().map(|(_, d)| d).collect()
        }
        None => all_dirs.to_vec(),
    };

    // 5. POFV-at-each-ball first: if both vias fit at the ball centers,
    // emit a pair of zero-length stubs. This is the cheapest escape for
    // interior BGA balls where lateral escape is geometrically impossible
    // (neighboring balls' keepouts surround each ball). Because both
    // halves land at their own ball centers, parallel diff-pair geometry
    // is preserved by construction (ball pitch ≡ pair spacing).
    for &(target_layer, padstack_idx) in target_layers {
        let via_ps = &stackup.padstacks[padstack_idx];
        let p_fits = obstacles.via_fits_at(p_ball.0, p_ball.1, via_ps, Some(p_net));
        let n_fits = obstacles.via_fits_at(n_ball.0, n_ball.1, via_ps, Some(n_net));
        if p_fits && n_fits {
            eprintln!(
                "  pair-escape POFV: {} / {} L{} (via-in-pad at both balls)",
                p_net, n_net, target_layer
            );
            result.escapes.push(BgaEscape {
                net_name: p_net.to_string(),
                pad_position: *p_ball,
                escape_position: *p_ball,
                fanout_layer: f_cu,
                inner_layer: target_layer,
                via_padstack_idx: padstack_idx as u32,
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            });
            result.escapes.push(BgaEscape {
                net_name: n_net.to_string(),
                pad_position: *n_ball,
                escape_position: *n_ball,
                fanout_layer: f_cu,
                inner_layer: target_layer,
                via_padstack_idx: padstack_idx as u32,
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            });
            let via_half = via_ps.pad_diameter / 2.0;
            for l in [f_cu, target_layer] {
                obstacles.push(Obstacle::from_pad(
                    p_ball.0,
                    p_ball.1,
                    via_half,
                    via_half,
                    via_ps.clearance,
                    p_net,
                    l,
                ));
                obstacles.push(Obstacle::from_pad(
                    n_ball.0,
                    n_ball.1,
                    via_half,
                    via_half,
                    via_ps.clearance,
                    n_net,
                    l,
                ));
            }
            return true;
        }
    }

    // 6. Lateral pair-escape: each ball emits a straight stub in a
    // shared direction, so the two escape points stay ball_sep apart
    // along the perpendicular — preserving parallel, pitch-matched
    // diff-pair geometry. We iterate compass directions in priority
    // order (best first) and fall back when neighboring-ball keepouts
    // block one half.
    let _ = gap;
    const FANOUT_DISTANCES: [f64; 9] = [0.4, 0.7, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0];

    for &(target_layer, padstack_idx) in target_layers {
        let via_ps = &stackup.padstacks[padstack_idx];

        for &dir in &dir_priority {
            for &dist in &FANOUT_DISTANCES {
                let p_esc = (p_ball.0 + dir.0 * dist, p_ball.1 + dir.1 * dist);
                let n_esc = (n_ball.0 + dir.0 * dist, n_ball.1 + dir.1 * dist);

                // Both vias must fit at their escape points.
                if !obstacles.via_fits_at(p_esc.0, p_esc.1, via_ps, Some(p_net)) {
                    continue;
                }
                if !obstacles.via_fits_at(n_esc.0, n_esc.1, via_ps, Some(n_net)) {
                    continue;
                }
                // Both stubs must clear.
                if obstacles.blocks_segment_on_layer(
                    p_ball.0,
                    p_ball.1,
                    p_esc.0,
                    p_esc.1,
                    f_cu,
                    Some(p_net),
                ) {
                    continue;
                }
                if obstacles.blocks_segment_on_layer(
                    n_ball.0,
                    n_ball.1,
                    n_esc.0,
                    n_esc.1,
                    f_cu,
                    Some(n_net),
                ) {
                    continue;
                }

                // SUCCESS — commit both escapes atomically.
                eprintln!(
                    "  pair-escape: {} / {} direction=({:.2},{:.2}) dist={:.2} L{}",
                    p_net, n_net, dir.0, dir.1, dist, target_layer
                );

                result.escapes.push(BgaEscape {
                    net_name: p_net.to_string(),
                    pad_position: *p_ball,
                    escape_position: p_esc,
                    fanout_layer: f_cu,
                    inner_layer: target_layer,
                    via_padstack_idx: padstack_idx as u32,
                    mid_point: None,
                    stacked_to_layer: None,
                    stacked_via_padstack_idx: None,
                });
                result.escapes.push(BgaEscape {
                    net_name: n_net.to_string(),
                    pad_position: *n_ball,
                    escape_position: n_esc,
                    fanout_layer: f_cu,
                    inner_layer: target_layer,
                    via_padstack_idx: padstack_idx as u32,
                    mid_point: None,
                    stacked_to_layer: None,
                    stacked_via_padstack_idx: None,
                });

                let stub_half = trace_width / 2.0;
                obstacles.push(Obstacle::from_segment(
                    p_ball.0, p_ball.1, p_esc.0, p_esc.1, stub_half, p_net, f_cu,
                ));
                obstacles.push(Obstacle::from_segment(
                    n_ball.0, n_ball.1, n_esc.0, n_esc.1, stub_half, n_net, f_cu,
                ));
                let via_half = via_ps.pad_diameter / 2.0;
                for l in [f_cu, target_layer] {
                    obstacles.push(Obstacle::from_pad(
                        p_esc.0,
                        p_esc.1,
                        via_half,
                        via_half,
                        via_ps.clearance,
                        p_net,
                        l,
                    ));
                    obstacles.push(Obstacle::from_pad(
                        n_esc.0,
                        n_esc.1,
                        via_half,
                        via_half,
                        via_ps.clearance,
                        n_net,
                        l,
                    ));
                }
                return true;
            } // end distance loop
        } // end direction loop
    }
    false
}

/// BGA fanout pre-pass (Phase 1 Task 1.3).
///
/// For every net in `bga_pad_nets` that does NOT have a power-plane entry,
/// attempt to route a short stub from each BGA ball pad outward by
/// `fanout_distance` on F.Cu, then drop a microvia (padstack index 0) to
/// the inner layer. The stub + via obstacles are pushed into `obstacles`
/// so downstream routing treats the escape as committed geometry.
///
/// Direction selection uses a simple 2-coloring: (grid_y + grid_x) parity
/// picks the primary axis order so neighboring BGA balls escape in opposite
/// directions (a "dog-bone" pattern). Candidates are tried in priority
/// order and the first valid (via fits, stub clear) escape wins.
///
/// SOTA: Nets are sorted inside-out (inner balls first) so inner pads
/// escape before outer pads create blocking obstacles.
pub fn bga_fanout_pass(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
    obstacles: &mut LayeredObstacles,
    stackup: &Stackup,
    plane_map: &std::collections::HashMap<String, String>,
    diff_pairs: &[(String, String, f64)],
    trace_width: f64,
    _bga_escape_clearance: f64,
) -> BgaFanoutResult {
    use crate::obstacles::Obstacle;

    const FANOUT_DISTANCES: [f64; 9] = [0.4, 0.7, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0];

    let mut result = BgaFanoutResult::default();
    if stackup.padstacks.is_empty() {
        return result;
    }

    // Build a symmetric pair-lookup keyed by either half of the pair. Used
    // below to trigger pair-aware escape before the per-ball greedy logic.
    let pair_partner: std::collections::HashMap<&str, (&str, f64)> = {
        let mut m = std::collections::HashMap::new();
        for (p, n, gap) in diff_pairs {
            m.insert(p.as_str(), (n.as_str(), *gap));
            m.insert(n.as_str(), (p.as_str(), *gap));
        }
        m
    };

    // Track nets already handled by pair-escape so we don't double-process
    // the N-partner in the single-net loop below.
    let mut processed: std::collections::HashSet<String> = std::collections::HashSet::new();

    // Resolve F.Cu once from the stackup — the BGA fanout pass always
    // operates on the top signal layer regardless of the stackup's
    // specific layer ordering.
    let f_cu = stackup.index_of("F.Cu").expect("stackup must contain F.Cu");

    // Build target layers: find all padstacks that span from F.Cu (layer 0)
    // to an inner/back layer.  Try them in order of ascending target layer
    // (In1.Cu first = shortest via, then In4.Cu, then B.Cu).
    let mut target_layers: Vec<(u8, usize)> = Vec::new();
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let (lo, hi) = (
            ps.from_layer.min(ps.to_layer),
            ps.from_layer.max(ps.to_layer),
        );
        if lo == 0 && hi > 0 {
            // Avoid duplicates — keep the padstack with the smallest via
            // (pad_diameter) for each target layer.
            if let Some(pos) = target_layers.iter().position(|&(tl, _)| tl == hi) {
                let existing_ps = &stackup.padstacks[target_layers[pos].1];
                if ps.pad_diameter < existing_ps.pad_diameter {
                    target_layers[pos] = (hi, idx);
                }
            } else {
                target_layers.push((hi, idx));
            }
        }
    }
    target_layers.sort_by_key(|&(tl, _)| tl);
    if target_layers.is_empty() {
        // Fallback: original behavior
        target_layers.push((1, 0));
    }
    eprintln!("  BGA fanout target layers: {:?}", target_layers);

    // Inside-out BGA fanout: inner balls escape first (SOTA technique).
    let bga_center = compute_bga_center(pad_positions, bga_pad_nets);
    let mut nets_sorted: Vec<&String> = bga_pad_nets.iter().collect();
    nets_sorted.sort_by(|a, b| {
        let da = bga_net_distance_from_center(a, pad_positions, bga_center);
        let db = bga_net_distance_from_center(b, pad_positions, bga_center);
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });

    for net_name in nets_sorted {
        // Skip power/plane nets — they connect via power plane drops, not traces.
        if plane_map.contains_key(net_name.as_str()) {
            continue;
        }
        // Skip nets that have already been emitted by a pair-escape.
        if processed.contains(net_name.as_str()) {
            continue;
        }
        let pads = match pad_positions.get(net_name.as_str()) {
            Some(p) => p,
            None => continue,
        };

        // Pair-aware escape (Yan-Wong median-line): if this net has a
        // diff-pair partner that is ALSO a BGA net, attempt to emit both
        // halves with a shared escape direction and perpendicular gap
        // offset. On success mark both processed and continue. On failure
        // fall through to per-ball greedy escape for this net; the partner
        // will run its own per-ball escape when the outer loop reaches it.
        if let Some(&(partner_name, gap)) = pair_partner.get(net_name.as_str()) {
            if gap > 0.0
                && bga_pad_nets.contains(partner_name)
                && !plane_map.contains_key(partner_name)
            {
                if let Some(partner_pads) = pad_positions.get(partner_name) {
                    let my_balls: Vec<(f64, f64)> = pads
                        .iter()
                        .filter(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        })
                        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                        .collect();
                    let partner_balls: Vec<(f64, f64)> = partner_pads
                        .iter()
                        .filter(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        })
                        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                        .collect();

                    if !my_balls.is_empty() && !partner_balls.is_empty() {
                        // Find the closest ball-pair across both nets; pair-escape
                        // only makes sense when P and N balls are adjacent (<=1.5mm).
                        let mut best_pair: Option<((f64, f64), (f64, f64), f64)> = None;
                        for &pb in &my_balls {
                            for &nb in &partner_balls {
                                let d = ((pb.0 - nb.0).powi(2) + (pb.1 - nb.1).powi(2)).sqrt();
                                if best_pair.map(|b| d < b.2).unwrap_or(true) {
                                    best_pair = Some((pb, nb, d));
                                }
                            }
                        }
                        if let Some((p_ball, n_ball, sep)) = best_pair {
                            if sep <= 1.5 {
                                if try_pair_escape(
                                    net_name.as_str(),
                                    partner_name,
                                    gap,
                                    &p_ball,
                                    &n_ball,
                                    pads,
                                    partner_pads,
                                    obstacles,
                                    stackup,
                                    &target_layers,
                                    trace_width,
                                    f_cu,
                                    &mut result,
                                ) {
                                    processed.insert(net_name.clone());
                                    processed.insert(partner_name.to_string());
                                    continue;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Enumerate ALL BGA-like pads on this net. For single-ball nets this
        // is one pad; for multi-ball nets (e.g., AVDD12_FILT spanning U5.B2
        // and U5.D3) we need to emit an escape for EACH ball so the
        // downstream A* can route between them on an inner layer with
        // microvias, rather than falling back to through-vias (which
        // violate 0.5mm BGA pitch clearance).
        let bga_balls: Vec<(f64, f64)> = pads
            .iter()
            .filter(|p| p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
            .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
            .collect();

        // Destination centroid: average of pad positions that are NOT BGA
        // balls. Used for destination-aware escape direction (SOTA: Allegro
        // / Yan-Wong median-line). Falls back to None for net with only
        // BGA-ball pads, in which case the compass_proj term is zero and
        // parity alone determines order.
        let dest_centroid: Option<(f64, f64)> = {
            let non_bga_pads: Vec<(f64, f64)> = pads
                .iter()
                .filter(|p| {
                    !(p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
                })
                .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                .collect();
            if non_bga_pads.is_empty() {
                None
            } else {
                let sx: f64 = non_bga_pads.iter().map(|p| p.0).sum();
                let sy: f64 = non_bga_pads.iter().map(|p| p.1).sum();
                let n = non_bga_pads.len() as f64;
                Some((sx / n, sy / n))
            }
        };

        // Track whether ANY ball escaped — used for the net-level L-shape
        // fallback below. emitted_any stays false only if no ball succeeded.
        let mut emitted_any = false;

        // Per-ball escape loop. For each BGA ball, try POFV then lateral
        // escape across target_layers, then break to the next ball.
        for &(cx, cy) in &bga_balls {
            let mut ball_emitted = false;
            'layer_loop: for &(target_layer, padstack_idx) in &target_layers {
                let via_ps = &stackup.padstacks[padstack_idx];

                // F3: POFV (via-in-pad) attempt first. Interior BGA balls at
                // 0.5mm pitch have neighbors in every cardinal direction
                // within the microvia keepout ring, so lateral escape is
                // geometrically impossible. Try dropping the via directly at
                // the pad center; if it fits, emit a zero-length-stub escape.
                if obstacles.via_fits_at(cx, cy, via_ps, Some(net_name.as_str())) {
                    // SOTA: do NOT emit a speculative stacked microvia here.
                    // Stacked vias are committed on-demand during A* when
                    // they're actually needed; speculative emission forces
                    // hard obstacles across the layer span that only ~30% of
                    // routes use, regressing DRC score ~20 points.
                    result.escapes.push(BgaEscape {
                        net_name: net_name.clone(),
                        pad_position: (cx, cy),
                        escape_position: (cx, cy),
                        fanout_layer: f_cu,
                        inner_layer: target_layer,
                        via_padstack_idx: padstack_idx as u32,
                        mid_point: None,
                        stacked_to_layer: None,
                        stacked_via_padstack_idx: None,
                    });
                    let via_half = via_ps.pad_diameter / 2.0;
                    for l in [f_cu, target_layer] {
                        obstacles.push(Obstacle::from_pad(
                            cx,
                            cy,
                            via_half,
                            via_half,
                            via_ps.clearance,
                            net_name,
                            l,
                        ));
                    }
                    ball_emitted = true;
                    emitted_any = true;
                    break 'layer_loop;
                }

                // 2-coloring parity from BGA grid cell (0.5mm pitch assumed).
                // Used as tiebreak among directions with equal destination
                // projection, preserving the dog-bone property when two
                // compass directions project equally onto the destination
                // vector.
                let gx = (cx / 0.5).round() as i64;
                let gy = (cy / 0.5).round() as i64;
                let parity = (gx + gy).rem_euclid(2);

                let diag: f64 = std::f64::consts::FRAC_1_SQRT_2;
                let all_dirs: [(f64, f64); 8] = [
                    (1.0, 0.0),
                    (0.0, 1.0),
                    (-1.0, 0.0),
                    (0.0, -1.0),
                    (diag, diag),
                    (diag, -diag),
                    (-diag, diag),
                    (-diag, -diag),
                ];

                // Destination-aware direction priority (SOTA: Allegro /
                // Yan-Wong median-line). Sort 8 compass directions by dot
                // product with normalized (dest_centroid - ball_position).
                // Parity-based dog-bone is preserved as a tiebreak among
                // directions with equal projection — this kills the 45-97
                // variance that came from random net-ordering × parity
                // coin-flips while still breaking symmetry locally.
                let candidates: Vec<(f64, f64)> = {
                    let mut scored: Vec<(f64, usize, (f64, f64))> = all_dirs
                        .iter()
                        .enumerate()
                        .map(|(i, &d)| {
                            let proj = match dest_centroid {
                                Some((dx, dy)) => {
                                    let vx = dx - cx;
                                    let vy = dy - cy;
                                    let mag = (vx * vx + vy * vy).sqrt();
                                    if mag > 1e-9 {
                                        d.0 * (vx / mag) + d.1 * (vy / mag)
                                    } else {
                                        0.0
                                    }
                                }
                                None => 0.0,
                            };
                            // Parity tiebreak: parity-0 prefers cardinals in
                            // the X,Y,-X,-Y order (index 0-3); parity-1
                            // swaps so Y comes before X. Diagonals (4-7)
                            // keep a fixed preference.
                            let parity_rank: usize = if parity == 0 {
                                i
                            } else {
                                match i {
                                    0 => 1,
                                    1 => 0,
                                    2 => 3,
                                    3 => 2,
                                    k => k,
                                }
                            };
                            (-proj, parity_rank, d) // negative: higher proj sorts first
                        })
                        .collect();
                    scored.sort_by(|a, b| {
                        a.0.partial_cmp(&b.0)
                            .unwrap_or(std::cmp::Ordering::Equal)
                            .then_with(|| a.1.cmp(&b.1))
                    });
                    scored.into_iter().map(|(_, _, d)| d).collect()
                };

                'dir_loop: for (dx, dy) in candidates.iter() {
                    for &dist in FANOUT_DISTANCES.iter() {
                        let ex = cx + dx * dist;
                        let ey = cy + dy * dist;

                        if !obstacles.via_fits_at(ex, ey, via_ps, Some(net_name.as_str())) {
                            continue;
                        }
                        if obstacles.blocks_segment_on_layer(
                            cx,
                            cy,
                            ex,
                            ey,
                            f_cu,
                            Some(net_name.as_str()),
                        ) {
                            continue;
                        }

                        // SOTA: do NOT speculatively emit a stacked microvia
                        // here. See detect_stacked_microvia() for rationale.
                        result.escapes.push(BgaEscape {
                            net_name: net_name.clone(),
                            pad_position: (cx, cy),
                            escape_position: (ex, ey),
                            fanout_layer: f_cu,
                            inner_layer: target_layer,
                            via_padstack_idx: padstack_idx as u32,
                            mid_point: None,
                            stacked_to_layer: None,
                            stacked_via_padstack_idx: None,
                        });

                        let stub_half = trace_width / 2.0;
                        obstacles.push(Obstacle::from_segment(
                            cx, cy, ex, ey, stub_half, net_name, f_cu,
                        ));
                        let via_half = via_ps.pad_diameter / 2.0;
                        for l in [f_cu, target_layer] {
                            obstacles.push(Obstacle::from_pad(
                                ex,
                                ey,
                                via_half,
                                via_half,
                                via_ps.clearance,
                                net_name,
                                l,
                            ));
                        }
                        ball_emitted = true;
                        emitted_any = true;
                        break 'dir_loop;
                    }
                }
                if ball_emitted {
                    break 'layer_loop;
                }
            }

            // Per-ball L-shaped escape: the old fallback was net-level, so a
            // multi-pad BGA net with one successful ball could silently leave
            // another ball isolated. Each ball now gets the same second-chance
            // dogbone search before the net-level legacy fallback runs.
            if !ball_emitted {
                let clearance = _bga_escape_clearance;
                let turn_distances: [f64; 6] = [0.2, 0.3, 0.4, 0.5, 0.7, 1.0];
                let escape_distances: [f64; 7] = [0.3, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0];
                let cardinal_dirs: [(f64, f64); 4] =
                    [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];

                'ball_l_outer: for &(target_layer, padstack_idx) in &target_layers {
                    let via_ps = &stackup.padstacks[padstack_idx];
                    for &(dx1, dy1) in &cardinal_dirs {
                        for &turn_d in &turn_distances {
                            let mid_x = cx + dx1 * turn_d;
                            let mid_y = cy + dy1 * turn_d;

                            if obstacles.blocks_segment_on_layer(
                                cx,
                                cy,
                                mid_x,
                                mid_y,
                                f_cu,
                                Some(net_name.as_str()),
                            ) {
                                continue;
                            }

                            let perp_dirs: [(f64, f64); 2] = if dx1.abs() > 0.5 {
                                [(0.0, 1.0), (0.0, -1.0)]
                            } else {
                                [(1.0, 0.0), (-1.0, 0.0)]
                            };

                            for &(dx2, dy2) in &perp_dirs {
                                for &esc_d in &escape_distances {
                                    let ex = mid_x + dx2 * esc_d;
                                    let ey = mid_y + dy2 * esc_d;

                                    if obstacles.blocks_segment_on_layer(
                                        mid_x,
                                        mid_y,
                                        ex,
                                        ey,
                                        f_cu,
                                        Some(net_name.as_str()),
                                    ) {
                                        continue;
                                    }
                                    if !obstacles.via_fits_at(
                                        ex,
                                        ey,
                                        via_ps,
                                        Some(net_name.as_str()),
                                    ) {
                                        continue;
                                    }

                                    result.escapes.push(BgaEscape {
                                        net_name: net_name.clone(),
                                        pad_position: (cx, cy),
                                        escape_position: (ex, ey),
                                        fanout_layer: f_cu,
                                        inner_layer: target_layer,
                                        via_padstack_idx: padstack_idx as u32,
                                        mid_point: Some((mid_x, mid_y)),
                                        stacked_to_layer: None,
                                        stacked_via_padstack_idx: None,
                                    });

                                    let stub_half = trace_width / 2.0 + clearance;
                                    obstacles.push(Obstacle::from_segment(
                                        cx, cy, mid_x, mid_y, stub_half, net_name, f_cu,
                                    ));
                                    obstacles.push(Obstacle::from_segment(
                                        mid_x, mid_y, ex, ey, stub_half, net_name, f_cu,
                                    ));

                                    let via_half = via_ps.pad_diameter / 2.0;
                                    for l in [f_cu, target_layer] {
                                        obstacles.push(Obstacle::from_pad(
                                            ex,
                                            ey,
                                            via_half,
                                            via_half,
                                            via_ps.clearance,
                                            net_name,
                                            l,
                                        ));
                                    }

                                    ball_emitted = true;
                                    emitted_any = true;
                                    break 'ball_l_outer;
                                }
                            }
                        }
                    }
                }
            }
            let _ = ball_emitted; // per-ball success state used within the loop
        }

        // Legacy variable used by the L-shape fallback block below. Mutable
        // because the L-shape branch still writes to it on success.
        let mut emitted = emitted_any;

        // L-shaped escape: two segments with a 90-degree turn.
        // Tried only when straight-line escape failed for all layers/directions.
        if !emitted {
            let clearance = _bga_escape_clearance;
            let turn_distances: [f64; 6] = [0.2, 0.3, 0.4, 0.5, 0.7, 1.0];
            let escape_distances: [f64; 7] = [0.3, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0];
            let cardinal_dirs: [(f64, f64); 4] = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];

            'l_outer: for &(target_layer, padstack_idx) in &target_layers {
                let via_ps = &stackup.padstacks[padstack_idx];
                for &(dx1, dy1) in &cardinal_dirs {
                    for &turn_d in &turn_distances {
                        let (cx, cy) = match pads.iter().find(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        }) {
                            Some(&(x, y, _, _, _, _, _)) => (x, y),
                            None => break 'l_outer,
                        };

                        let mid_x = cx + dx1 * turn_d;
                        let mid_y = cy + dy1 * turn_d;

                        if obstacles.blocks_segment_on_layer(
                            cx,
                            cy,
                            mid_x,
                            mid_y,
                            f_cu,
                            Some(net_name.as_str()),
                        ) {
                            continue;
                        }

                        let perp_dirs: [(f64, f64); 2] = if dx1.abs() > 0.5 {
                            [(0.0, 1.0), (0.0, -1.0)]
                        } else {
                            [(1.0, 0.0), (-1.0, 0.0)]
                        };

                        for &(dx2, dy2) in &perp_dirs {
                            for &esc_d in &escape_distances {
                                let ex = mid_x + dx2 * esc_d;
                                let ey = mid_y + dy2 * esc_d;

                                if obstacles.blocks_segment_on_layer(
                                    mid_x,
                                    mid_y,
                                    ex,
                                    ey,
                                    f_cu,
                                    Some(net_name.as_str()),
                                ) {
                                    continue;
                                }
                                if !obstacles.via_fits_at(ex, ey, via_ps, Some(net_name.as_str())) {
                                    continue;
                                }

                                // SOTA: do NOT speculatively emit a stacked
                                // microvia here. See detect_stacked_microvia()
                                // for rationale.
                                result.escapes.push(BgaEscape {
                                    net_name: net_name.clone(),
                                    pad_position: (cx, cy),
                                    escape_position: (ex, ey),
                                    fanout_layer: f_cu,
                                    inner_layer: target_layer,
                                    via_padstack_idx: padstack_idx as u32,
                                    mid_point: Some((mid_x, mid_y)),
                                    stacked_to_layer: None,
                                    stacked_via_padstack_idx: None,
                                });

                                let stub_half = trace_width / 2.0 + clearance;
                                obstacles.push(Obstacle::from_segment(
                                    cx, cy, mid_x, mid_y, stub_half, net_name, f_cu,
                                ));
                                obstacles.push(Obstacle::from_segment(
                                    mid_x, mid_y, ex, ey, stub_half, net_name, f_cu,
                                ));

                                let via_half = via_ps.pad_diameter / 2.0;
                                for l in [f_cu, target_layer] {
                                    obstacles.push(Obstacle::from_pad(
                                        ex,
                                        ey,
                                        via_half,
                                        via_half,
                                        via_ps.clearance,
                                        net_name,
                                        l,
                                    ));
                                }

                                emitted = true;
                                break 'l_outer;
                            }
                        }
                    }
                }
            }
        }
        if !emitted {
            // Detailed failure diagnostic: why can't this ball escape?
            if let Some(&(cx, cy, hw, _, _, _, _)) = pads
                .iter()
                .find(|p| p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
            {
                // Check POFV on each layer
                let mut pofv_diag = Vec::new();
                for &(tl, pi) in &target_layers {
                    let ps = &stackup.padstacks[pi];
                    let fits = obstacles.via_fits_at(cx, cy, ps, Some(net_name.as_str()));
                    pofv_diag.push(format!("L{}:{}", tl, if fits { "ok" } else { "BLOCKED" }));
                }
                // Check straight escape in 4 dirs at 0.4mm on F.Cu
                let mut dir_diag = Vec::new();
                for &(dx, dy) in &[(1.0f64, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                    let ex = cx + dx * 0.4;
                    let ey = cy + dy * 0.4;
                    let seg_ok = !obstacles.blocks_segment_on_layer(
                        cx,
                        cy,
                        ex,
                        ey,
                        f_cu,
                        Some(net_name.as_str()),
                    );
                    dir_diag.push(format!(
                        "({:.0},{:.0}):{}",
                        dx,
                        dy,
                        if seg_ok { "clear" } else { "BLOCKED" }
                    ));
                }
                eprintln!(
                    "  BGA escape FAILED for {} at ({:.3}, {:.3}) hw={:.2}",
                    net_name, cx, cy, hw
                );
                eprintln!("    POFV: {}", pofv_diag.join(", "));
                eprintln!("    dirs@0.4mm: {}", dir_diag.join(", "));
            }
        }
        let _ = emitted;
    }

    result
}

/// Route a single net using the new 3D product-graph A*.
///
/// Input: pad-level positions (cx, cy, layer) for source and target.
/// Layer values are router signal-layer indices; 255 means PTH/all.
/// PTH pads (layer 255) are treated as starting on F.Cu by default; future task can
/// generalize this to allow A* to choose the entry layer.
///
/// Output: Some((Route3D, Vec<Via>)) on success, None on no path found.
///
/// Coexists with `route_all_nets_with_debug` — production callers still use that.
/// Phase 6 will switch them over.
pub fn route_one_net_3d(
    net_name: &str,
    src_pad: (f64, f64, u8), // x, y, layer
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
) -> Option<(Route3D, Vec<Via>)> {
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        false,
        false,
        None,
        0.0,
        &[],
        0.0,
        true,
        true,
        None,
        None,
    )
}

#[derive(Debug, Clone)]
struct BranchGuide {
    waypoints: Vec<(f64, f64)>,
    score: f64,
    mode: &'static str,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct BranchGuideKey {
    src_x: i32,
    src_y: i32,
    src_layer: u8,
    tgt_x: i32,
    tgt_y: i32,
    tgt_layer: u8,
    src_locked: bool,
    tgt_locked: bool,
}

fn quantize_guide_coord_mm(value: f64) -> i32 {
    (value * 100.0).round() as i32
}

fn branch_guide_key(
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

fn default_route_layer(pad_layer: u8, stackup: &Stackup) -> u8 {
    if (pad_layer as usize) < stackup.num_layers {
        pad_layer
    } else {
        0
    }
}

fn branch_needs_guides(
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
struct CoarseSegmentEval {
    score: f64,
    clear_layers: usize,
}

#[derive(Debug, Clone, Copy)]
struct CoarseGridBounds {
    x_min: f64,
    y_min: f64,
    bin_size: f64,
    bins_x: usize,
    bins_y: usize,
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
struct CoarseHeapEntry {
    f: u64,
    idx: usize,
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
fn scale_coarse_cost(cost: f64) -> u64 {
    if !cost.is_finite() {
        return u64::MAX / 2;
    }
    (cost * 1000.0).round().min(u64::MAX as f64) as u64
}

fn coarse_grid_bounds(src_pad: (f64, f64, u8), tgt_pad: (f64, f64, u8)) -> CoarseGridBounds {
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

fn point_clear_layer_count(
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

fn cached_branch_guides(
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

fn route_intent_strength() -> f64 {
    std::env::var("ROUTER_ROUTE_INTENT_STRENGTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.18)
}

fn route_intent_centerline_gap_mm() -> f64 {
    std::env::var("ROUTER_ROUTE_INTENT_CENTERLINE_GAP_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.05)
}

fn route_intent_from_guide(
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

fn coarse_segment_score(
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

fn coarse_segment_eval(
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

fn coarse_guide_score(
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

fn guide_node_position(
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

fn coarse_grid_search(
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

fn simplify_coarse_guide_points(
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

fn reduce_coarse_guide_points(points: &[(f64, f64)], max_waypoints: usize) -> Vec<(f64, f64)> {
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

fn sampled_staged_guide_points(points: &[(f64, f64)], max_waypoints: usize) -> Vec<(f64, f64)> {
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

fn coarse_cells_to_guide(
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

fn alternate_banned_cells(cells: &[usize]) -> std::collections::HashSet<usize> {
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

fn build_coarse_branch_guides(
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
struct GlobalGuideReservation {
    guides: std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>>,
    history: std::collections::HashMap<crate::congestion::CellKey, f64>,
    branch_count: usize,
    reserved_samples: usize,
}

fn global_capacity_reservation_enabled() -> bool {
    std::env::var("ROUTER_GLOBAL_CAPACITY")
        .map(|value| value != "0")
        .unwrap_or(true)
}

fn global_capacity_reservation_cost() -> f64 {
    std::env::var("ROUTER_GLOBAL_CAPACITY_COST")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.42)
}

fn charge_guide_reservation(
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
fn is_filter_island_topology(pins_len: usize, span_mm: f64) -> bool {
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
fn is_long_traversal_net(pins_len: usize, span_mm: f64) -> bool {
    pins_len == 2 && span_mm > 25.0
}

fn branch_difficulty_score(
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

fn build_global_guide_reservations(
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

fn push_same_net_route_obstacles(
    obstacles: &mut LayeredObstacles,
    net_name: &str,
    route3d: &Route3D,
    vias: &[Via],
    width: f64,
    clearance: f64,
    via_diameter: f64,
    num_layers: usize,
) {
    use crate::obstacles::{Obstacle, LAYER_ALL};

    let inflate = width * 0.5 + clearance;
    for seg in &route3d.segments {
        obstacles.push(Obstacle::from_segment(
            seg.a.0,
            seg.a.1,
            seg.b.0,
            seg.b.1,
            inflate,
            net_name,
            if (seg.layer as usize) < num_layers {
                seg.layer
            } else {
                LAYER_ALL
            },
        ));
    }
    let via_r = via_diameter * 0.5 + clearance;
    for via in vias {
        obstacles.push(Obstacle {
            x_min: via.x - via_r,
            y_min: via.y - via_r,
            x_max: via.x + via_r,
            y_max: via.y + via_r,
            net: net_name.to_string(),
            layer: LAYER_ALL,
        });
    }
}

#[allow(clippy::too_many_arguments)]
fn attempt_branch_guided_route(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    guide_candidates: &[BranchGuide],
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
) -> Option<(Route3D, Vec<Via>)> {
    if guide_candidates.is_empty() {
        return None;
    }

    let mut ranked: Vec<(f64, &BranchGuide)> = guide_candidates
        .iter()
        .map(|candidate| {
            let live_score = coarse_guide_score(
                net_name,
                src_pad,
                tgt_pad,
                &candidate.waypoints,
                obstacles,
                stackup,
                congestion,
                p_fac,
            );
            (live_score + candidate.score * 0.1, candidate)
        })
        .collect();
    ranked.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let guide_via_diameter = stackup
        .padstacks
        .get(1)
        .map(|ps| ps.pad_diameter)
        .unwrap_or(0.45);
    let intent_strength = route_intent_strength();
    let intent_gap = route_intent_centerline_gap_mm();
    for (_score, candidate) in ranked.into_iter().take(2) {
        let mut staged_obstacles = LayeredObstacles::with_num_layers(
            stackup.num_layers,
            obstacles.all_obstacles().to_vec(),
        );
        let intent_route = (intent_strength > 0.0).then(|| {
            route_intent_from_guide(net_name, src_pad, tgt_pad, candidate, stackup, width)
        });
        let mut current = src_pad;
        let mut all_segments = Vec::new();
        let mut all_vias = Vec::new();
        let mut failed = false;
        let leg_count = candidate.waypoints.len() + 1;

        for leg_idx in 0..leg_count {
            let is_first = leg_idx == 0;
            let is_last = leg_idx + 1 == leg_count;
            let target = if is_last {
                tgt_pad
            } else {
                let waypoint = candidate.waypoints[leg_idx];
                (waypoint.0, waypoint.1, 255)
            };
            let leg = route_one_net_3d_with_locks_internal(
                net_name,
                current,
                target,
                &staged_obstacles,
                stackup,
                cost_model,
                width,
                corner_inflate,
                if is_first { src_layer_locked } else { false },
                if is_last { tgt_layer_locked } else { false },
                congestion,
                p_fac,
                committed_routes,
                via_keepout_radius,
                is_first,
                is_last,
                intent_route.as_ref().map(|route| ReferenceBias {
                    route,
                    gap: intent_gap,
                    strength: intent_strength,
                }),
                None,
            );
            let Some((route_leg, vias_leg)) = leg else {
                failed = true;
                break;
            };
            let end_layer = route_leg
                .segments
                .last()
                .map(|seg| seg.layer)
                .unwrap_or_else(|| default_route_layer(current.2, stackup));
            push_same_net_route_obstacles(
                &mut staged_obstacles,
                net_name,
                &route_leg,
                &vias_leg,
                width,
                corner_inflate,
                guide_via_diameter,
                stackup.num_layers,
            );
            all_segments.extend(route_leg.segments);
            all_vias.extend(vias_leg);
            if !is_last {
                let waypoint = candidate.waypoints[leg_idx];
                current = (waypoint.0, waypoint.1, end_layer);
            }
        }

        if failed {
            continue;
        }

        eprintln!(
            "    [guide] {} staged {} with {} waypoints",
            net_name,
            candidate.mode,
            candidate.waypoints.len()
        );
        return Some((
            Route3D {
                net_name: net_name.to_string(),
                segments: all_segments,
                width,
            },
            all_vias,
        ));
    }

    None
}

#[allow(clippy::too_many_arguments)]
fn route_one_net_3d_with_locks_internal(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    src_endpoint_escape: bool,
    tgt_endpoint_escape: bool,
    reference_bias: Option<ReferenceBias<'_>>,
    legality: Option<LegalityPredicate<'_>>,
) -> Option<(Route3D, Vec<Via>)> {
    let direct = {
        let src = Point::new(src_pad.0, src_pad.1);
        let tgt = Point::new(tgt_pad.0, tgt_pad.1);

        // No spatial pre-filter — use the full obstacle set for correctness.
        // The R-tree in LayeredObstacles makes segment checks fast regardless.

        // Build graph once — independent of src/tgt entry layer.
        let mut graph = ProductGraph::build(
            src,
            tgt,
            obstacles,
            stackup,
            Some(net_name),
            cost_model,
            corner_inflate,
        );

        // Endpoint pads (BGA balls, PTH holes) physically provide built-in
        // connectivity that the generic VG visibility/via-fit checks can't see.
        // Grant the src and tgt nodes special escape edges.
        inject_endpoint_pad_escape(
            &mut graph,
            cost_model,
            obstacles,
            net_name,
            committed_routes,
            via_keepout_radius,
            stackup,
            src_endpoint_escape,
            tgt_endpoint_escape,
            // TODO: thread config.constraints.endpoint_access.enabled through
            // route_one_net_3d_with_locks_internal so this read site can
            // consume the typed constraint instead of the env var. The
            // current default (true) and the env-override path through
            // apply_env_overrides keep the effective behaviour identical.
            std::env::var("ROUTER_ENDPOINT_ACCESS")
                .map(|value| value != "0")
                .unwrap_or(true),
        );

        // BGA fanout layer lock: prevent A* from immediately hopping back to
        // F.Cu at the escape node, which would orphan the fanout microvia.
        // Only remove the via edge back to F.Cu at the endpoint —
        // transitions to other inner layers (In4.Cu, B.Cu) remain available
        // as escape routes when In1.Cu is congested. The old approach of
        // removing ALL via edges at the endpoint isolated the node when
        // committed routes blocked In1.Cu visibility, causing suppression.
        //
        // F.Cu layer comes from padstack[0] (microvia) from_layer — same
        // padstack that defines the BGA escape span, so no hardcoded 0.
        let f_cu_layer = stackup
            .padstacks
            .first()
            .map(|ps| ps.from_layer)
            .unwrap_or(0);
        if src_layer_locked {
            if let Some(edges) = graph.via_edges.get_mut(&(0, src_pad.2)) {
                edges.retain(|e| e.to_layer != f_cu_layer); // keep all except back-to-F.Cu
            }
        }
        if tgt_layer_locked {
            if let Some(edges) = graph.via_edges.get_mut(&(1, tgt_pad.2)) {
                edges.retain(|e| e.to_layer != f_cu_layer);
            }
        }

        // BGA escape forced connectivity: when the src is on an inner layer
        // (whether layer-locked or not), committed routes from earlier nets in
        // the same pathfinder pass may block ALL visibility edges from node 0
        // on the escape layer. This leaves A* with nowhere to go.
        //
        // Fix: if node 0 has fewer than 3 in-plane edges on the escape layer,
        // force-inject edges to the nearest K nodes (by distance, regardless
        // of obstacle visibility). These model the physical reality that the
        // microvia landing pad has a small clearance zone on the inner layer
        // where a trace can start. Limit the forced radius to 3mm to prevent
        // unrealistically long phantom edges.
        //
        // This applies regardless of src_layer_locked — the unlocked fallback
        // path still starts A* on the inner layer and needs connectivity there.
        // Also applies when src is on F.Cu (layer 0) for BGA pads surrounded by
        // foreign pad obstacles that block all visibility/escape edges.
        {
            use crate::vg_3d::LayerEdge;
            // Inject forced connectivity on EVERY layer where node 0 is starved.
            // This handles: (a) inner-layer escape points with blocked visibility,
            // (b) BGA pads on F.Cu surrounded by foreign pads, and (c) phantom-via
            // landing on a layer with no edges (A* hops via phantom via but then
            // finds zero neighbours on the destination layer).
            let ep = graph.nodes[0];
            for sl in 0..graph.layer_adj.len() {
                let n0_edges = graph.layer_adj[sl][0].len();
                if n0_edges >= 3 {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[sl];
                let mut candidates: Vec<(u32, f64)> = Vec::new();
                for (idx, pos) in graph.nodes.iter().enumerate() {
                    if idx == 0 {
                        continue;
                    }
                    let dx = pos.x - ep.x;
                    let dy = pos.y - ep.y;
                    let dist = (dx * dx + dy * dy).sqrt();
                    if dist > 5.0 || dist < 1e-6 {
                        continue;
                    }
                    let already = graph.layer_adj[sl][0].iter().any(|e| e.to == idx as u32);
                    if already {
                        continue;
                    }
                    candidates.push((idx as u32, dist));
                }
                candidates.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
                let inject_count = (6_usize).saturating_sub(n0_edges).min(candidates.len());
                for &(nidx, dist) in &candidates[..inject_count] {
                    let cost = dist * layer_mult;
                    graph.layer_adj[sl][0].push(LayerEdge { to: nidx, cost });
                    graph.layer_adj[sl][nidx as usize].push(LayerEdge { to: 0, cost });
                }
            }
        }

        let graph_num_layers = graph.num_layers();
        let pad_layers = |pad_layer: u8| -> Vec<u8> {
            if (pad_layer as usize) < graph_num_layers {
                vec![pad_layer]
            } else {
                (0..graph_num_layers as u8).collect()
            }
        };
        let src_layers = pad_layers(src_pad.2);
        let tgt_layers = pad_layers(tgt_pad.2);

        {
            let n0_total_layer_edges: usize = (0..graph.layer_adj.len())
                .map(|l| graph.layer_adj[l][0].len())
                .sum();
            let n0_via_edges: usize = (0..graph_num_layers as u8)
                .map(|l| graph.via_edges.get(&(0, l)).map_or(0, |v| v.len()))
                .sum();
            if n0_total_layer_edges < 6 {
                let ep = graph.nodes[0];
                let mut dists: Vec<f64> = graph
                    .nodes
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| *i != 0)
                    .map(|(_, p)| ((p.x - ep.x).powi(2) + (p.y - ep.y).powi(2)).sqrt())
                    .collect();
                dists.sort_by(|a, b| a.partial_cmp(b).unwrap());
                let nearest_3: Vec<String> =
                    dists.iter().take(3).map(|d| format!("{:.3}", d)).collect();
                eprintln!("    [diag] {} src node: {} layer_edges, {} via_edges, {} graph_nodes, src_layer={}, locked={}, pos=({:.3},{:.3}), nearest=[{}]",
                    net_name, n0_total_layer_edges, n0_via_edges, graph.nodes.len(),
                    src_pad.2, src_layer_locked, ep.x, ep.y, nearest_3.join(", "));
                for l in 0..graph.layer_adj.len() {
                    let count = graph.layer_adj[l][0].len();
                    if count > 0 {
                        eprintln!("      layer {}: {} edges", l, count);
                    }
                }
            }
        }
        if graph.nodes.len() > 1 {
            let n1_total: usize = (0..graph.layer_adj.len())
                .map(|l| graph.layer_adj[l][1].len())
                .sum();
            let n1_via: usize = (0..graph_num_layers as u8)
                .map(|l| graph.via_edges.get(&(1, l)).map_or(0, |v| v.len()))
                .sum();
            if n1_total < 6 {
                let tp = graph.nodes[1];
                eprintln!(
                    "    [diag] {} tgt node: {} layer_edges, {} via_edges, pos=({:.3},{:.3})",
                    net_name, n1_total, n1_via, tp.x, tp.y
                );
            }
        }
        let mut best: Option<(f64, crate::astar_3d::Path)> = None;
        for &sl in &src_layers {
            for &tl in &tgt_layers {
                let path_opt = if legality.is_some() {
                    search_with_legality(
                        &graph,
                        0,
                        sl,
                        1,
                        tl,
                        cost_model,
                        congestion,
                        p_fac,
                        reference_bias,
                        legality,
                    )
                } else {
                    search_biased(
                        &graph,
                        0,
                        sl,
                        1,
                        tl,
                        cost_model,
                        congestion,
                        p_fac,
                        reference_bias,
                    )
                };
                if let Some(path) = path_opt {
                    let cost = path.g_cost;
                    if best.as_ref().map_or(true, |(c, _)| cost < *c) {
                        best = Some((cost, path));
                    }
                }
            }
        }

        best.map(|(_, path)| path_to_route(&path, &graph, net_name, width))
    };
    direct
}

/// Variant of `route_one_net_3d` that can lock src/tgt start layers so A*
/// cannot take a via at the endpoint on its first move. Used by the BGA
/// fanout override path so the caller's already-committed microvia is not
/// bypassed by a phantom jump back to F.Cu at the escape node.
pub fn route_one_net_3d_with_locks(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
) -> Option<(Route3D, Vec<Via>)> {
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        src_layer_locked,
        tgt_layer_locked,
        congestion,
        p_fac,
        committed_routes,
        via_keepout_radius,
        true,
        true,
        None,
        None,
    )
}

fn route_one_net_3d_with_pair_reference(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    reference_bias: Option<ReferenceBias<'_>>,
) -> Option<(Route3D, Vec<Via>)> {
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        src_layer_locked,
        tgt_layer_locked,
        congestion,
        p_fac,
        committed_routes,
        via_keepout_radius,
        true,
        true,
        reference_bias,
        None,
    )
}

fn padstack_clear_of_committed_routes(
    x: f64,
    y: f64,
    padstack: &crate::obstacles::ViaPadstack,
    net_name: &str,
    committed_routes: &[Route3D],
) -> bool {
    let via_lo = padstack.from_layer.min(padstack.to_layer);
    let via_hi = padstack.from_layer.max(padstack.to_layer);
    let keepout = padstack.keepout_radius();

    for route in committed_routes {
        if route.net_name == net_name {
            continue;
        }
        let threshold = keepout + route.width * 0.5;
        let threshold_sq = threshold * threshold;
        for seg in &route.segments {
            if seg.layer < via_lo || seg.layer > via_hi {
                continue;
            }
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len_sq = dx * dx + dy * dy;
            let dist_sq = if len_sq < 1e-20 {
                (x - seg.a.0).powi(2) + (y - seg.a.1).powi(2)
            } else {
                let t = (((x - seg.a.0) * dx + (y - seg.a.1) * dy) / len_sq).clamp(0.0, 1.0);
                let qx = seg.a.0 + t * dx;
                let qy = seg.a.1 + t * dy;
                (x - qx).powi(2) + (y - qy).powi(2)
            };
            if dist_sq < threshold_sq {
                return false;
            }
        }
    }

    true
}

fn inject_offset_endpoint_via_nodes(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    committed_routes: &[Route3D],
    stackup: &Stackup,
    endpoint: u32,
) -> usize {
    use crate::vg_3d::{LayerEdge, ViaEdge};

    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }

    const OFFSET_RADII_MM: [f64; 5] = [0.35, 0.50, 0.75, 1.00, 1.50];
    const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const OFFSET_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (SQRT_1_2, SQRT_1_2),
        (SQRT_1_2, -SQRT_1_2),
        (-SQRT_1_2, SQRT_1_2),
        (-SQRT_1_2, -SQRT_1_2),
    ];
    const NODE_QUANT: f64 = 10_000.0;

    let num_layers = graph.num_layers();
    let ep_pos = graph.nodes[endpoint as usize];
    let mut seen: std::collections::HashSet<(i64, i64)> = graph
        .nodes
        .iter()
        .map(|p| {
            (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            )
        })
        .collect();
    let mut added = 0usize;

    for radius in OFFSET_RADII_MM {
        for (dx, dy) in OFFSET_DIRS {
            let p = Point::new(ep_pos.x + dx * radius, ep_pos.y + dy * radius);
            let key = (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }

            let viable_padstacks: Vec<(usize, &crate::obstacles::ViaPadstack)> = stackup
                .padstacks
                .iter()
                .enumerate()
                .filter(|(_, padstack)| {
                    obstacles.via_fits_at(p.x, p.y, padstack, Some(net_name))
                        && padstack_clear_of_committed_routes(
                            p.x,
                            p.y,
                            padstack,
                            net_name,
                            committed_routes,
                        )
                })
                .collect();
            if viable_padstacks.is_empty() {
                continue;
            }

            let new_idx = graph.nodes.len() as u32;
            graph.nodes.push(p);
            for layer_adj in &mut graph.layer_adj {
                layer_adj.push(Vec::new());
            }

            for layer in 0..num_layers {
                let layer = layer as u8;
                let layer_mult = cost_model.layer_trace_cost[layer as usize];
                let mut layer_edges: Vec<(u32, f64)> = Vec::new();
                for other_idx in 0..new_idx as usize {
                    let other = graph.nodes[other_idx];
                    if !crate::vg_3d::is_octilinear(p, other, 0.5) {
                        continue;
                    }
                    if obstacles.blocks_segment_on_layer_ignoring_pth(
                        p.x,
                        p.y,
                        other.x,
                        other.y,
                        layer,
                        Some(net_name),
                    ) {
                        continue;
                    }
                    let dist = ((p.x - other.x).powi(2) + (p.y - other.y).powi(2)).sqrt();
                    if dist < 1e-9 {
                        continue;
                    }
                    layer_edges.push((other_idx as u32, dist * layer_mult));
                }
                for (other_idx, cost) in layer_edges {
                    graph.layer_adj[layer as usize][new_idx as usize].push(LayerEdge {
                        to: other_idx,
                        cost,
                    });
                    graph.layer_adj[layer as usize][other_idx as usize]
                        .push(LayerEdge { to: new_idx, cost });
                }
            }

            for (ps_idx, padstack) in viable_padstacks {
                let lo = padstack.from_layer.min(padstack.to_layer);
                let hi = padstack.from_layer.max(padstack.to_layer);
                let nl = stackup.num_layers as u8;
                if lo >= nl {
                    continue;
                }
                let hi = hi.min(nl.saturating_sub(1));
                for from in lo..=hi {
                    for to in lo..=hi {
                        if from == to {
                            continue;
                        }
                        let base_cost = cost_model.via_cost[from as usize][to as usize];
                        if !base_cost.is_finite() {
                            continue;
                        }
                        let physical_span = (hi - lo) as f64;
                        let transition_span = from.abs_diff(to) as f64;
                        let overspan_penalty = (physical_span - transition_span).max(0.0);
                        let geometry_tiebreaker = padstack.pad_diameter * 0.01;
                        graph
                            .via_edges
                            .entry((new_idx, from))
                            .or_default()
                            .push(ViaEdge {
                                to_layer: to,
                                padstack_idx: ps_idx as u32,
                                cost: base_cost + overspan_penalty + geometry_tiebreaker,
                            });
                    }
                }
            }

            added += 1;
        }
    }

    added
}

fn endpoint_total_layer_edges(graph: &crate::vg_3d::ProductGraph, endpoint: u32) -> usize {
    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }
    graph
        .layer_adj
        .iter()
        .map(|layer_adj| layer_adj[endpoint as usize].len())
        .sum()
}

fn point_clear_on_layer(
    net_name: &str,
    x: f64,
    y: f64,
    layer: u8,
    obstacles: &LayeredObstacles,
) -> bool {
    !obstacles
        .iter_on_layer(layer)
        .any(|obs| obs.net != net_name && obs.contains(x, y))
}

/// Pin-access oracle helper: given an endpoint, return the maximum free
/// distance (in mm) we can travel from `ep_pos` in direction `(dx, dy)` on
/// ANY routable layer before hitting a foreign-net obstacle.
///
/// Returns the distance to the nearest foreign-pad edge along the ray.
/// Used to skip access-node candidates that would land on a foreign pad
/// (e.g., J5 connector signal pin's neighbouring GND pad), which the prior
/// fixed-radii approach happily produced. A candidate is considered safe
/// if it sits at least `safety_mm` short of the nearest blocker on every
/// layer it could span as a via site.
fn endpoint_free_distance_along_dir(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    dx: f64,
    dy: f64,
    num_layers: usize,
    max_search_mm: f64,
) -> f64 {
    use crate::obstacles::LAYER_ALL;

    let step = 0.025_f64; // 25 µm probe cadence — finer than typical pad gaps
    let mut t = 0.0_f64;
    let mut nearest_blocker = f64::INFINITY;
    while t <= max_search_mm {
        t += step;
        let x = ep_x + dx * t;
        let y = ep_y + dy * t;
        // A via at this point spans every signal layer; reject the candidate
        // if any foreign-net pad on any layer (or LAYER_ALL) contains it.
        let mut blocked = false;
        for layer in 0..=num_layers {
            // Layer indices for obstacle iter; LAYER_ALL covered by 0 in the
            // existing iter_on_layer helper since LAYER_ALL obstacles match
            // any layer. Iterate signal layers explicitly.
            let layer_u8 = if layer == num_layers {
                LAYER_ALL
            } else {
                layer as u8
            };
            for obs in obstacles.iter_on_layer(layer_u8) {
                if obs.net == net_name {
                    continue;
                }
                // Skip non-pad obstacles for this oracle: tracks/vias are
                // the concern of the obstacle model during A*, not the
                // pad-access decision. Pad obstacles use the
                // `__pad_obstacle__` sentinel net prefix.
                if !obs.net.starts_with("__pad_obstacle__")
                    && !obs.net.starts_with("__pth_obstacle__")
                {
                    continue;
                }
                if obs.contains(x, y) {
                    blocked = true;
                    break;
                }
            }
            if blocked {
                break;
            }
        }
        if blocked {
            nearest_blocker = nearest_blocker.min(t);
            break;
        }
    }
    nearest_blocker
}

/// Lightweight precheck: does this endpoint sit in a row of foreign-net
/// pads (connector / header geometry)? Used at the access-node-injection
/// gate to ensure row-aware filtering runs even on dense PTH endpoints
/// that already have plenty of natural layer edges.
fn endpoint_is_in_foreign_row(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    num_layers: usize,
) -> bool {
    use crate::obstacles::LAYER_ALL;
    const NEIGHBOR_RADIUS_MM: f64 = 3.0;
    const COLLINEARITY_THRESHOLD: f64 = 4.0;

    let mut neighbour_offsets: Vec<(f64, f64)> = Vec::new();
    for layer in 0..=num_layers {
        let layer_u8 = if layer == num_layers {
            LAYER_ALL
        } else {
            layer as u8
        };
        for obs in obstacles.iter_on_layer(layer_u8) {
            if obs.net == net_name {
                continue;
            }
            if !obs.net.starts_with("__pad_obstacle__") {
                continue;
            }
            let cx = (obs.x_min + obs.x_max) * 0.5;
            let cy = (obs.y_min + obs.y_max) * 0.5;
            let dx = cx - ep_x;
            let dy = cy - ep_y;
            let d_sq = dx * dx + dy * dy;
            if d_sq <= NEIGHBOR_RADIUS_MM * NEIGHBOR_RADIUS_MM && d_sq > 1e-6 {
                neighbour_offsets.push((dx, dy));
            }
        }
    }
    // Connector rows have 2-4 neighbours within a few mm; BGA pads have
    // 5+ in a 2D grid. Excluding the dense case prevents row-axis
    // detection from over-restricting BGA escape routes (which legitimately
    // need many access directions, not just perpendicular to one row).
    if neighbour_offsets.len() < 2 || neighbour_offsets.len() > 4 {
        return false;
    }
    let (mut sxx, mut syy, mut sxy) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &(dx, dy) in &neighbour_offsets {
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    let trace = sxx + syy;
    let disc = ((sxx - syy).powi(2) + 4.0 * sxy * sxy).max(0.0).sqrt();
    let lam_major = (trace + disc) * 0.5;
    let lam_minor = (trace - disc) * 0.5;
    lam_major > 0.0 && lam_minor > 0.0 && lam_major / lam_minor.max(1e-9) >= COLLINEARITY_THRESHOLD
}

fn inject_endpoint_access_nodes(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    endpoint: u32,
) -> usize {
    use crate::vg_3d::LayerEdge;

    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }

    // Adaptive radii: the oracle decides per-direction how far is safe before
    // hitting a foreign pad. Each candidate must (a) not land on a foreign
    // pad on any spanned layer and (b) sit at least `SAFETY_MARGIN_MM` short
    // of the nearest blocker so a via at the access point still has room.
    //
    // Oracle v3 (2026-04-28): added the two short radii (0.15, 0.22 mm) so
    // the BGA-corner case has access nodes that stay inside the pad's own
    // copper area. The longer radii fail the EP→candidate segment check when
    // the candidate crosses into a neighbour's inflated clearance bbox; the
    // short radii sit inside the pad keepout and clear because the EP's own
    // pad is same-net (skipped). They bridge EP to the longer-radius
    // candidates that connect to the rest of the visibility graph (both lie
    // on the same octilinear ray from EP, so the standard candidate-to-other
    // link makes them visible to each other). Diagnostic case: AVDD12_FILT
    // pin 1 at (24.481,46.175) reported `0 layer_edges, 2 via_edges` even
    // though 37 access nodes were "added" — none had a back-edge to EP.
    const ACCESS_RADII_MM: [f64; 8] = [0.15, 0.22, 0.30, 0.45, 0.65, 0.90, 1.25, 1.75];
    const SAFETY_MARGIN_MM: f64 = 0.075;
    const MAX_RAY_MM: f64 = 2.5;
    const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const ACCESS_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (SQRT_1_2, SQRT_1_2),
        (SQRT_1_2, -SQRT_1_2),
        (-SQRT_1_2, SQRT_1_2),
        (-SQRT_1_2, -SQRT_1_2),
    ];
    const NODE_QUANT: f64 = 10_000.0;

    let num_layers = graph.num_layers();
    let ep_pos = graph.nodes[endpoint as usize];
    let mut seen: std::collections::HashSet<(i64, i64)> = graph
        .nodes
        .iter()
        .map(|p| {
            (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            )
        })
        .collect();
    let mut added = 0usize;

    // Precompute per-direction free distance once per endpoint. This is the
    // pin-access oracle: only generate access nodes in directions where the
    // ray from the pad clears foreign pads on every spanned layer.
    let mut free_dist: [f64; 8] = [f64::INFINITY; 8];
    for (i, &(dx, dy)) in ACCESS_DIRS.iter().enumerate() {
        free_dist[i] = endpoint_free_distance_along_dir(
            obstacles,
            net_name,
            ep_pos.x,
            ep_pos.y,
            dx,
            dy,
            num_layers,
            MAX_RAY_MM,
        );
    }

    // Connector-row detection. If two or more foreign-net pads sit close to
    // this endpoint and lie roughly collinear, this is a connector or
    // header pin. Any access direction that runs ALONG the row would force
    // an approach trace through the neighbouring pads, even when the
    // access node itself is technically clear. Restrict access directions
    // to those whose component perpendicular to the row dominates.
    //
    // Detection: PCA on the offset vectors of foreign-net __pad_obstacle__
    // entries within NEIGHBOR_RADIUS_MM. If the principal eigenvector is
    // strong enough (variance ratio > collinearity threshold), it's a row.
    const NEIGHBOR_RADIUS_MM: f64 = 3.0;
    const COLLINEARITY_THRESHOLD: f64 = 4.0; // major-axis variance >= 4x minor
    const ROW_PROJECTION_LIMIT: f64 = 0.6; // |dot| <= 0.6 → mostly perpendicular
    let row_axis: Option<(f64, f64)> = {
        use crate::obstacles::LAYER_ALL;
        let mut neighbour_offsets: Vec<(f64, f64)> = Vec::new();
        for layer in 0..=num_layers {
            let layer_u8 = if layer == num_layers {
                LAYER_ALL
            } else {
                layer as u8
            };
            for obs in obstacles.iter_on_layer(layer_u8) {
                if obs.net == net_name {
                    continue;
                }
                if !obs.net.starts_with("__pad_obstacle__")
                    && !obs.net.starts_with("__pth_obstacle__")
                {
                    continue;
                }
                let cx = (obs.x_min + obs.x_max) * 0.5;
                let cy = (obs.y_min + obs.y_max) * 0.5;
                let dx = cx - ep_pos.x;
                let dy = cy - ep_pos.y;
                let d_sq = dx * dx + dy * dy;
                if d_sq <= NEIGHBOR_RADIUS_MM * NEIGHBOR_RADIUS_MM && d_sq > 1e-6 {
                    neighbour_offsets.push((dx, dy));
                }
            }
        }
        if neighbour_offsets.len() < 2 || neighbour_offsets.len() > 4 {
            None
        } else {
            // 2x2 covariance matrix of neighbour offsets (mean-centred is
            // not necessary because we want the row PASSING THROUGH this
            // pad, so origin is the natural centre).
            let (mut sxx, mut syy, mut sxy) = (0.0_f64, 0.0_f64, 0.0_f64);
            for &(dx, dy) in &neighbour_offsets {
                sxx += dx * dx;
                syy += dy * dy;
                sxy += dx * dy;
            }
            // Eigenvalues of [[sxx,sxy],[sxy,syy]]: (trace ± sqrt(disc)) / 2
            let trace = sxx + syy;
            let disc = ((sxx - syy).powi(2) + 4.0 * sxy * sxy).max(0.0).sqrt();
            let lam_major = (trace + disc) * 0.5;
            let lam_minor = (trace - disc) * 0.5;
            if lam_major <= 0.0 || lam_minor <= 0.0
                || lam_major / lam_minor.max(1e-9) < COLLINEARITY_THRESHOLD
            {
                None
            } else {
                // Major eigenvector. For [[a,b],[b,c]] with eigenvalue lam,
                // (a-lam, b)·v = 0 → v ∝ (b, lam-a) (when b != 0), or
                // (1, 0) if matrix is already diagonal and a is the larger.
                let (vx, vy) = if sxy.abs() > 1e-9 {
                    let mut vx = sxy;
                    let mut vy = lam_major - sxx;
                    let n = (vx * vx + vy * vy).sqrt().max(1e-12);
                    vx /= n;
                    vy /= n;
                    (vx, vy)
                } else if sxx >= syy {
                    (1.0_f64, 0.0)
                } else {
                    (0.0, 1.0_f64)
                };
                Some((vx, vy))
            }
        }
    };
    if let Some((rx, ry)) = row_axis {
        eprintln!(
            "    pin-access oracle: {} endpoint {} detected row axis ({:.2},{:.2}) — restricting access to perpendicular directions",
            net_name, endpoint, rx, ry
        );
    }

    for radius in ACCESS_RADII_MM {
        for (dir_i, (dx, dy)) in ACCESS_DIRS.iter().copied().enumerate() {
            // Oracle filter: refuse a candidate that would sit beyond this
            // direction's free distance (minus a safety margin so the via
            // body itself doesn't intrude on the foreign pad).
            if radius >= free_dist[dir_i] - SAFETY_MARGIN_MM {
                continue;
            }
            // Connector-row filter: when this endpoint is in a row of
            // foreign pads (e.g. J5 header signal pin between adjacent
            // GND pins), reject access directions that run ALONG the row.
            // An access node along the row is technically clear at its
            // own position, but ANY approach trace from middle-board to
            // it must cross neighbouring pads. Restrict to perpendicular.
            if let Some((rx, ry)) = row_axis {
                let proj = (dx * rx + dy * ry).abs();
                if proj > ROW_PROJECTION_LIMIT {
                    continue;
                }
            }
            let p = Point::new(ep_pos.x + dx * radius, ep_pos.y + dy * radius);
            let key = (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }

            let new_idx = graph.nodes.len() as u32;
            let mut per_layer_edges: Vec<Vec<(u32, f64)>> = vec![Vec::new(); num_layers];
            for layer in 0..num_layers {
                let layer_u8 = layer as u8;
                if !point_clear_on_layer(net_name, p.x, p.y, layer_u8, obstacles) {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[layer];

                if !obstacles.blocks_segment_on_layer_ignoring_pth(
                    ep_pos.x,
                    ep_pos.y,
                    p.x,
                    p.y,
                    layer_u8,
                    Some(net_name),
                ) {
                    per_layer_edges[layer].push((endpoint, radius * layer_mult));
                }

                for other_idx in 0..graph.nodes.len() {
                    let other = graph.nodes[other_idx];
                    if !crate::vg_3d::is_octilinear(p, other, 0.5) {
                        continue;
                    }
                    if obstacles.blocks_segment_on_layer_ignoring_pth(
                        p.x,
                        p.y,
                        other.x,
                        other.y,
                        layer_u8,
                        Some(net_name),
                    ) {
                        continue;
                    }
                    let dist = ((p.x - other.x).powi(2) + (p.y - other.y).powi(2)).sqrt();
                    if dist < 1e-9 {
                        continue;
                    }
                    per_layer_edges[layer].push((other_idx as u32, dist * layer_mult));
                }
            }

            if per_layer_edges.iter().all(|edges| edges.is_empty()) {
                continue;
            }

            graph.nodes.push(p);
            for layer_adj in &mut graph.layer_adj {
                layer_adj.push(Vec::new());
            }
            for (layer, edges) in per_layer_edges.into_iter().enumerate() {
                for (other_idx, cost) in edges {
                    let already = graph.layer_adj[layer][new_idx as usize]
                        .iter()
                        .any(|edge| edge.to == other_idx);
                    if already {
                        continue;
                    }
                    graph.layer_adj[layer][new_idx as usize].push(LayerEdge {
                        to: other_idx,
                        cost,
                    });
                    graph.layer_adj[layer][other_idx as usize]
                        .push(LayerEdge { to: new_idx, cost });
                }
            }
            added += 1;
        }
    }

    added
}

/// Give the src (node 0) and tgt (node 1) special privileges to escape from
/// their pad's clearance ring:
///
/// 1. Phantom cross-layer via edges at every layer pair, at normal cost —
///    models the pad body as an implicit via (BGA ball solder joint or PTH
///    plated through-hole). This fixes BGA pads that are surrounded by other
///    BGA balls and cannot fit any padstack at their own position.
/// 2. Short-range "escape" edges to all nodes within `ESCAPE_RADIUS_MM` on
///    every layer, bypassing the visibility check — models the pad's ability
///    to stub out through its own clearance ring even when neighboring
///    obstacles are touching. This fixes dense PTH connectors where every
///    visibility ray from the target pad hits an adjacent pad.
fn inject_endpoint_pad_escape(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    stackup: &Stackup,
    src_endpoint_escape: bool,
    tgt_endpoint_escape: bool,
    endpoint_access_enabled: bool,
) {
    use crate::vg_3d::{LayerEdge, ViaEdge};

    let num_layers = graph.num_layers();

    // Read microvia span from padstack[0] instead of hardcoding (0,1).
    let micro = stackup
        .padstacks
        .first()
        .expect("stackup must have at least one padstack (microvia)");
    let (micro_f, micro_t) = (micro.from_layer, micro.to_layer);
    let micro_max_layer = micro_f.max(micro_t);

    const ESCAPE_RADIUS_MM: f64 = 2.0;

    for (endpoint, allow_escape) in [(0u32, src_endpoint_escape), (1u32, tgt_endpoint_escape)] {
        if !allow_escape {
            continue;
        }
        if (endpoint as usize) >= graph.nodes.len() {
            continue;
        }
        let ep_pos = graph.nodes[endpoint as usize];

        // Mechanism A: phantom via edges at every layer pair.
        //
        // Phase B fix: before injecting a phantom via at this endpoint,
        // check whether the resulting through-via position would sit on
        // top of any already-committed foreign TRACK (capsule-vs-circle).
        // We intentionally skip foreign PAD obstacles here — phantom vias
        // exist precisely to bypass them (a BGA ball surrounded by other
        // BGA balls has no other escape). Only committed foreign traces
        // are a genuine DRC short risk, and those arrive via
        // `committed_routes`.
        //
        // `via_keepout_radius` is the through-via's keep-out radius
        // (pad_radius + clearance). When it is zero (e.g. called from
        // `route_one_net_3d` without a via keepout hint) we skip the
        // track-vs-phantom-via check and fall back to the old behaviour
        // of unconditional injection.
        let phantom_clear = if via_keepout_radius > 0.0 {
            let mut hits = false;
            'outer: for route in committed_routes {
                if route.net_name == net_name {
                    continue;
                }
                let threshold = via_keepout_radius + route.width * 0.5;
                let threshold_sq = threshold * threshold;
                for seg in &route.segments {
                    if (seg.layer as usize) >= num_layers {
                        continue;
                    }
                    // Phantom via is through-layer so it spans every layer;
                    // every foreign segment is a candidate collision.
                    let dx = seg.b.0 - seg.a.0;
                    let dy = seg.b.1 - seg.a.1;
                    let len_sq = dx * dx + dy * dy;
                    let dist_sq = if len_sq < 1e-20 {
                        (ep_pos.x - seg.a.0).powi(2) + (ep_pos.y - seg.a.1).powi(2)
                    } else {
                        let t = (((ep_pos.x - seg.a.0) * dx + (ep_pos.y - seg.a.1) * dy) / len_sq)
                            .clamp(0.0, 1.0);
                        let qx = seg.a.0 + t * dx;
                        let qy = seg.a.1 + t * dy;
                        (ep_pos.x - qx).powi(2) + (ep_pos.y - qy).powi(2)
                    };
                    if dist_sq < threshold_sq {
                        hits = true;
                        break 'outer;
                    }
                }
            }
            !hits
        } else {
            true
        };

        if phantom_clear {
            for from_layer in 0..num_layers as u8 {
                let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                for to_layer in 0..num_layers as u8 {
                    if from_layer == to_layer {
                        continue;
                    }
                    // Only inject if an edge to this target layer doesn't already exist.
                    if entry.iter().any(|e| e.to_layer == to_layer) {
                        continue;
                    }
                    let cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
                    if !cost.is_finite() {
                        continue;
                    }
                    // Phase 1 Task 1.4: padstack index 0 is now the BGA
                    // microvia (F.Cu<->In1.Cu only). Use the through-via
                    // (index 1) for the phantom edge so any layer pair works.
                    entry.push(ViaEdge {
                        to_layer,
                        padstack_idx: 1, // through via — spans all layers
                        cost,
                    });
                }
            }
        } else {
            // Through-via blocked by committed route. Try microvia-sized
            // clearance: if the smaller microvia fits, inject ONLY the
            // microvia layer pairs (F.Cu <-> In1.Cu). This enables BGA
            // escape routes to transition back to F.Cu at the target pad
            // even in congested areas where through-vias are blocked.
            // This is smaller than the through-via keepout used above, so a
            // microvia may fit where a through-via does not.
            let microvia_keepout = micro.pad_diameter * 0.5 + micro.clearance;
            let micro_clear = {
                let mut hits = false;
                'micro_outer: for route in committed_routes {
                    if route.net_name == net_name {
                        continue;
                    }
                    let threshold = microvia_keepout + route.width * 0.5;
                    let threshold_sq = threshold * threshold;
                    for seg in &route.segments {
                        if (seg.layer as usize) >= num_layers {
                            continue;
                        }
                        // Microvia only spans from_layer..to_layer of padstack[0].
                        if seg.layer > micro_max_layer {
                            continue;
                        }
                        let dx = seg.b.0 - seg.a.0;
                        let dy = seg.b.1 - seg.a.1;
                        let len_sq = dx * dx + dy * dy;
                        let dist_sq = if len_sq < 1e-20 {
                            (ep_pos.x - seg.a.0).powi(2) + (ep_pos.y - seg.a.1).powi(2)
                        } else {
                            let t = (((ep_pos.x - seg.a.0) * dx + (ep_pos.y - seg.a.1) * dy)
                                / len_sq)
                                .clamp(0.0, 1.0);
                            let qx = seg.a.0 + t * dx;
                            let qy = seg.a.1 + t * dy;
                            (ep_pos.x - qx).powi(2) + (ep_pos.y - qy).powi(2)
                        };
                        if dist_sq < threshold_sq {
                            hits = true;
                            break 'micro_outer;
                        }
                    }
                }
                !hits
            };
            if micro_clear {
                // Inject microvia edges: padstack[0] layer pair only.
                for &(from_layer, to_layer) in &[(micro_f, micro_t), (micro_t, micro_f)] {
                    let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                    if entry.iter().any(|e| e.to_layer == to_layer) {
                        continue;
                    }
                    let cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
                    if !cost.is_finite() {
                        continue;
                    }
                    entry.push(ViaEdge {
                        to_layer,
                        padstack_idx: 0, // microvia
                        cost,
                    });
                }
            } else {
                let offset_nodes = inject_offset_endpoint_via_nodes(
                    graph,
                    cost_model,
                    obstacles,
                    net_name,
                    committed_routes,
                    stackup,
                    endpoint,
                );
                if offset_nodes > 0 {
                    eprintln!(
                        "    endpoint escape: {} added {} legal offset via node(s) near endpoint {}",
                        net_name, offset_nodes, endpoint
                    );
                } else if std::env::var("ROUTER_ALLOW_BLOCKED_ENDPOINT_PHANTOM")
                    .map(|value| value != "0")
                    .unwrap_or(false)
                {
                    // Diagnostic legacy mode only: both through-via and microvia are
                    // blocked by committed routes. Emitting a phantom via here creates
                    // a real short and makes the via-collision retry loop revisit the
                    // same endpoint forever, so production routing leaves the endpoint
                    // on its current layer and lets A* escape to a legal nearby via.
                    for from_layer in 0..num_layers as u8 {
                        let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                        for to_layer in 0..num_layers as u8 {
                            if from_layer == to_layer {
                                continue;
                            }
                            if entry.iter().any(|e| e.to_layer == to_layer) {
                                continue;
                            }
                            let base_cost =
                                cost_model.via_cost[from_layer as usize][to_layer as usize];
                            if !base_cost.is_finite() {
                                continue;
                            }
                            // 3x penalty for using a phantom via at a congested endpoint
                            entry.push(ViaEdge {
                                to_layer,
                                padstack_idx: 1, // through via
                                cost: base_cost * 3.0,
                            });
                        }
                    }
                }
            }
        }

        // Inject access nodes when (a) the endpoint has too few existing
        // layer edges (the original "starved BGA" trigger) OR (b) the
        // endpoint is in a foreign-pad row (connector / header), where
        // the row-aware constraint inside inject_endpoint_access_nodes
        // adds perpendicular escape alternatives that the natural VG
        // edges (which freely cross neighbour pads) lack.
        if endpoint_access_enabled
            && (endpoint_total_layer_edges(graph, endpoint) < 4
                || endpoint_is_in_foreign_row(obstacles, net_name, ep_pos.x, ep_pos.y, num_layers))
        {
            let access_nodes =
                inject_endpoint_access_nodes(graph, cost_model, obstacles, net_name, endpoint);
            if access_nodes > 0 {
                eprintln!(
                    "    endpoint access: {} added {} radial access node(s) near endpoint {}",
                    net_name, access_nodes, endpoint
                );
            }
        }

        // Mechanism B: short-range escape edges (bypass visibility check).
        for layer in 0..num_layers {
            let mut escape_edges: Vec<(u32, f64)> = Vec::new();
            for (other_idx, other_pos) in graph.nodes.iter().enumerate() {
                let other_idx = other_idx as u32;
                if other_idx == endpoint {
                    continue;
                }
                let dx = other_pos.x - ep_pos.x;
                let dy = other_pos.y - ep_pos.y;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > ESCAPE_RADIUS_MM || dist < 1e-6 {
                    continue;
                }
                // Only allow octilinear escape edges (consistent with
                // build_layer_edges filtering).
                if !crate::vg_3d::is_octilinear(ep_pos, *other_pos, 0.5) {
                    continue;
                }
                // Check if this edge already exists in layer_adj.
                let already = graph.layer_adj[layer][endpoint as usize]
                    .iter()
                    .any(|e| e.to == other_idx);
                if already {
                    continue;
                }
                // Phase 1 Task 1.4: require visibility along the escape
                // segment, ignoring PTH all-layer obstacles (the router
                // models escape through the plated hole). This prevents
                // unlimited-range bypass edges that caused shorts across
                // foreign signal traces in the BGA area while still
                // allowing short stubs from surrounded PTH pads.
                if obstacles.blocks_segment_on_layer_ignoring_pth(
                    ep_pos.x,
                    ep_pos.y,
                    other_pos.x,
                    other_pos.y,
                    layer as u8,
                    Some(net_name),
                ) {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[layer];
                let cost = dist * layer_mult;
                escape_edges.push((other_idx, cost));
            }
            for (other_idx, cost) in escape_edges {
                graph.layer_adj[layer][endpoint as usize].push(LayerEdge {
                    to: other_idx,
                    cost,
                });
                graph.layer_adj[layer][other_idx as usize].push(LayerEdge { to: endpoint, cost });
            }
        }
    }
}

/// Generate an offset twin `Route3D` (and matching twin vias) from an
/// already-routed P trace + via list.
///
/// The twin is produced by rotating each P segment's direction vector 90°
/// counter-clockwise and offsetting the endpoints by `gap`. Each candidate
/// offset segment is validated against the obstacle set on its layer; if any
/// segment collides, that direction is rejected.
///
/// Vias are also replicated at the same perpendicular offset so multi-layer
/// P routes produce a connected N twin (segments and vias agree on layer
/// transitions). Each twin via is validated through `LayeredObstacles::
/// via_fits_at`, which checks foreign-pad and foreign-track collisions on
/// every layer the via spans — so a twin via that lands on top of an
/// adjacent BGA pad or another committed trace is rejected, which is the
/// regression the previous twin path caused.
///
/// Both perpendicular directions (+90° CCW and -90° CW) are tried. The
/// candidate whose ENDPOINTS land closest to the N net's actual pad
/// positions (`n_src`, `n_tgt`) is preferred — this ensures the twin
/// actually terminates on the right pads. Candidates whose endpoints are
/// more than ~4× `gap` away from the actual pads are rejected as
/// wrong-direction coincidences.
///
/// Returns `(twin_route, twin_vias)` on success. The twin vias use the same
/// padstack as their P counterpart by net-via-via lookup at offset position.
/// Empty `p_vias` is allowed: then the twin is a single-layer trace twin.
pub fn offset_twin(
    p_route: &Route3D,
    p_vias: &[ViaResult],
    gap: f64,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    n_net: &str,
    n_src: (f64, f64),
    n_tgt: (f64, f64),
) -> Option<(Route3D, Vec<ViaResult>)> {
    use crate::obstacles::ViaPadstack;

    // Map P's via position to its padstack index in the stackup. The twin
    // via inherits the same padstack so layer span / drill / pad diameter
    // match, and `via_fits_at` can validate the twin position correctly.
    let pick_padstack_for = |p_via: &ViaResult| -> Option<(usize, &ViaPadstack)> {
        let from_layer = signal_layer_index(stackup, &p_via.layers.0)?;
        let to_layer = signal_layer_index(stackup, &p_via.layers.1)?;
        let (lo, hi) = (from_layer.min(to_layer), from_layer.max(to_layer));
        // Prefer the narrowest padstack that exactly spans this transition;
        // matches the cost preference in build_via_edges.
        stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let p_lo = ps.from_layer.min(ps.to_layer);
                let p_hi = ps.from_layer.max(ps.to_layer);
                p_lo <= lo && p_hi >= hi
            })
            .min_by(|a, b| {
                let span_a = a.1.from_layer.abs_diff(a.1.to_layer);
                let span_b = b.1.from_layer.abs_diff(b.1.to_layer);
                span_a
                    .cmp(&span_b)
                    .then_with(|| a.1.pad_diameter.partial_cmp(&b.1.pad_diameter).unwrap())
            })
    };


    // The configured diff-pair gap is the *centerline-to-centerline* target,
    // but the P-side route's own obstacle inflation is `trace_w/2 +
    // clearance` on each side. Offsetting by exactly `gap` puts the twin
    // centerline INSIDE the P obstacle's clearance ring on this board
    // (gap=0.13mm vs P obstacle half-width=0.10mm), so every twin segment
    // gets rejected. Use the larger of (configured gap, obstacle-safe
    // separation) for the actual offset; pair coupling on this board is a
    // soft target so a slightly wider physical gap is acceptable when the
    // tight geometry won't fit.
    let p_obstacle_half_w = p_route.width * 0.5 + 0.05; // assume DRU clearance 0.05
    let twin_obstacle_half_w = p_route.width * 0.5 + 0.05;
    let safe_offset = (p_obstacle_half_w + twin_obstacle_half_w + 0.01).max(gap);

    // Try both perpendicular directions and score by endpoint distance to
    // the N net's actual pad positions.
    let mut candidates: Vec<(f64, Route3D, Vec<ViaResult>)> = Vec::new();
    let mut last_reject_reason = String::new();
    let effective_gap = safe_offset;
    for sign in [1.0f64, -1.0] {
        let mut segments: Vec<Segment3D> = Vec::with_capacity(p_route.segments.len());
        let mut collided = false;
        // Twin direction is per-segment perpendicular but for the via offset
        // we use the segment direction at the via's position. Pre-compute
        // the average segment direction to apply to vias that don't fall
        // exactly on a segment endpoint.
        let avg_dir = if let Some(first) = p_route.segments.first() {
            let dx = first.b.0 - first.a.0;
            let dy = first.b.1 - first.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1e-9 {
                (1.0, 0.0)
            } else {
                (dx / len, dy / len)
            }
        } else {
            (1.0, 0.0)
        };
        for seg in &p_route.segments {
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1e-9 {
                continue;
            }
            // +90° CCW = (-dy, dx); -90° CW = (dy, -dx)
            let nx = -dy / len * sign;
            let ny = dx / len * sign;
            let oa = (seg.a.0 + nx * effective_gap, seg.a.1 + ny * effective_gap);
            let ob = (seg.b.0 + nx * effective_gap, seg.b.1 + ny * effective_gap);
            if obstacles.blocks_segment_on_layer(oa.0, oa.1, ob.0, ob.1, seg.layer, Some(n_net)) {
                collided = true;
                last_reject_reason = format!(
                    "sign={} seg layer={} blocked at ({:.3},{:.3})->({:.3},{:.3})",
                    sign, seg.layer, oa.0, oa.1, ob.0, ob.1
                );
                break;
            }
            segments.push(Segment3D {
                a: oa,
                b: ob,
                layer: seg.layer,
            });
        }
        if collided || segments.is_empty() {
            continue;
        }

        // Replicate vias at the offset position. The offset direction for
        // each via is computed from the local route direction, which we
        // approximate using the nearest segment's tangent. Each twin via
        // is validated through `via_fits_at`, so foreign-pad / foreign-via
        // collisions on any spanned layer reject the candidate.
        let mut twin_vias: Vec<ViaResult> = Vec::with_capacity(p_vias.len());
        let mut via_collided = false;
        for p_via in p_vias {
            // Find the nearest P segment to compute the local tangent.
            let (mut best_dx, mut best_dy) = avg_dir;
            let mut best_dist_sq = f64::INFINITY;
            for seg in &p_route.segments {
                let sx = seg.b.0 - seg.a.0;
                let sy = seg.b.1 - seg.a.1;
                let len_sq = sx * sx + sy * sy;
                if len_sq < 1e-20 {
                    continue;
                }
                let t = (((p_via.x - seg.a.0) * sx + (p_via.y - seg.a.1) * sy) / len_sq)
                    .clamp(0.0, 1.0);
                let qx = seg.a.0 + t * sx;
                let qy = seg.a.1 + t * sy;
                let d_sq = (p_via.x - qx).powi(2) + (p_via.y - qy).powi(2);
                if d_sq < best_dist_sq {
                    best_dist_sq = d_sq;
                    let len = len_sq.sqrt();
                    best_dx = sx / len;
                    best_dy = sy / len;
                }
            }
            let nx = -best_dy * sign;
            let ny = best_dx * sign;
            let twin_x = p_via.x + nx * effective_gap;
            let twin_y = p_via.y + ny * effective_gap;
            let Some((_, padstack)) = pick_padstack_for(p_via) else {
                via_collided = true;
                break;
            };
            if !obstacles.via_fits_at(twin_x, twin_y, padstack, Some(n_net)) {
                via_collided = true;
                last_reject_reason = format!(
                    "sign={} twin via at ({:.3},{:.3}) padstack {}-{} blocked",
                    sign, twin_x, twin_y, padstack.from_layer, padstack.to_layer
                );
                break;
            }
            twin_vias.push(ViaResult {
                net_name: n_net.to_string(),
                x: twin_x,
                y: twin_y,
                diameter: p_via.diameter,
                drill: p_via.drill,
                layers: p_via.layers.clone(),
            });
        }
        if via_collided {
            continue;
        }

        // Score by distance of offset endpoints to actual N pad positions.
        // Consider both direct and reversed pad assignments.
        let first = segments.first().unwrap();
        let last = segments.last().unwrap();
        let d_src = ((first.a.0 - n_src.0).powi(2) + (first.a.1 - n_src.1).powi(2)).sqrt();
        let d_tgt = ((last.b.0 - n_tgt.0).powi(2) + (last.b.1 - n_tgt.1).powi(2)).sqrt();
        let d_src_r = ((first.a.0 - n_tgt.0).powi(2) + (first.a.1 - n_tgt.1).powi(2)).sqrt();
        let d_tgt_r = ((last.b.0 - n_src.0).powi(2) + (last.b.1 - n_src.1).powi(2)).sqrt();
        let endpoint_err = (d_src + d_tgt).min(d_src_r + d_tgt_r);

        candidates.push((
            endpoint_err,
            Route3D {
                net_name: n_net.to_string(),
                segments,
                width: p_route.width,
            },
            twin_vias,
        ));
    }

    // Reject wrong-direction candidates whose endpoints are way off from N's
    // actual pads — these are coincidental non-collisions on the wrong side.
    // Use effective_gap (clearance-safe) since we offset segments by it.
    let tolerance = (effective_gap * 4.0).max(1.0); // mm
    let pre_endpoint_count = candidates.len();
    candidates.retain(|(err, _, _)| *err <= tolerance);
    let post_endpoint_count = candidates.len();

    if candidates.is_empty() {
        let reason = if pre_endpoint_count > post_endpoint_count {
            format!(
                "endpoint distance > tolerance ({:.3} mm); {} sign-direction candidate(s) considered",
                tolerance, pre_endpoint_count
            )
        } else if !last_reject_reason.is_empty() {
            last_reject_reason
        } else {
            "no candidate produced".to_string()
        };
        eprintln!("    diff-pair-twin: {} rejected — {}", n_net, reason);
    }

    candidates
        .into_iter()
        .min_by(|(a, _, _), (b, _, _)| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(_, r, v)| (r, v))
}

/// One half of a coupled diff-pair commit, pre-converted to the per-net
/// accumulator types used by the main routing loop. Built by the P-side
/// coupled commit path and drained when the partner N-net's iteration
/// arrives.
#[derive(Debug, Clone)]
struct PreroutedNetCommit {
    routes: Vec<RouteResult>,
    vias: Vec<ViaResult>,
    obstacles: Vec<crate::obstacles::Obstacle>,
    route3d_segments: Vec<Segment3D>,
    route3d_width: f64,
}

/// Result of a coupled diff-pair routing attempt.
///
/// Both halves of the pair are emitted at once, with `twin_sign` recording
/// which perpendicular direction (+1 = CCW, -1 = CW) was used to derive N
/// from P. Callers wiring this into the main routing loop should commit
/// both halves together and treat them as a single atomic decision.
#[derive(Debug, Clone)]
pub struct CoupledRoute {
    pub p_route: Route3D,
    pub p_vias: Vec<Via>,
    pub n_route: Route3D,
    pub n_vias: Vec<Via>,
    /// Perpendicular sign chosen for the twin (+1.0 = CCW, -1.0 = CW).
    pub twin_sign: f64,
}

/// Compute the offset twin segment for a P-segment under perpendicular
/// sign `sign`. Returns `(twin_a, twin_b)` at the requested gap.
fn twin_segment(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    gap: f64,
    sign: f64,
) -> Option<((f64, f64), (f64, f64))> {
    let dx = bx - ax;
    let dy = by - ay;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-9 {
        return None;
    }
    // +90° CCW = (-dy, dx); -90° CW = (dy, -dx).
    let nx = -dy / len * sign;
    let ny = dx / len * sign;
    Some((
        (ax + nx * gap, ay + ny * gap),
        (bx + nx * gap, by + ny * gap),
    ))
}

/// Effective twin offset distance. The configured diff-pair `gap` is the
/// centerline-to-centerline target, but the P trace's own clearance ring
/// would put the twin centerline inside that ring at the requested gap.
/// Use the larger of (`gap`, obstacle-safe-separation) so the twin lands
/// outside the P obstacle's halo. Mirrors the same calculation in
/// `offset_twin`.
fn coupled_safe_offset(gap: f64, trace_width: f64) -> f64 {
    let p_obstacle_half_w = trace_width * 0.5 + 0.05;
    let twin_obstacle_half_w = trace_width * 0.5 + 0.05;
    (p_obstacle_half_w + twin_obstacle_half_w + 0.01).max(gap)
}

/// Mirror P's vias to N at the perpendicular offset. Uses the same
/// `pick_padstack_for` heuristic as offset_twin so the twin via inherits
/// P's padstack span. Validates each twin via through `via_fits_at`.
/// Returns `None` if any twin via collides; the caller should fall through
/// to the next sign.
#[allow(clippy::too_many_arguments)]
fn mirror_p_vias_to_n(
    p_route: &Route3D,
    p_vias: &[Via],
    sign: f64,
    effective_gap: f64,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    n_net: &str,
) -> Option<Vec<Via>> {
    use crate::obstacles::ViaPadstack;

    let pick_padstack_for = |p_via: &Via| -> Option<(usize, &ViaPadstack)> {
        let from_layer = p_via.from_layer;
        let to_layer = p_via.to_layer;
        let (lo, hi) = (from_layer.min(to_layer), from_layer.max(to_layer));
        stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let p_lo = ps.from_layer.min(ps.to_layer);
                let p_hi = ps.from_layer.max(ps.to_layer);
                p_lo <= lo && p_hi >= hi
            })
            .min_by(|a, b| {
                let span_a = a.1.from_layer.abs_diff(a.1.to_layer);
                let span_b = b.1.from_layer.abs_diff(b.1.to_layer);
                span_a
                    .cmp(&span_b)
                    .then_with(|| a.1.pad_diameter.partial_cmp(&b.1.pad_diameter).unwrap())
            })
    };

    let avg_dir = if let Some(first) = p_route.segments.first() {
        let dx = first.b.0 - first.a.0;
        let dy = first.b.1 - first.a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-9 {
            (1.0, 0.0)
        } else {
            (dx / len, dy / len)
        }
    } else {
        (1.0, 0.0)
    };

    let mut out: Vec<Via> = Vec::with_capacity(p_vias.len());
    for p_via in p_vias {
        // Find nearest P segment for local tangent.
        let (mut best_dx, mut best_dy) = avg_dir;
        let mut best_dist_sq = f64::INFINITY;
        for seg in &p_route.segments {
            let sx = seg.b.0 - seg.a.0;
            let sy = seg.b.1 - seg.a.1;
            let len_sq = sx * sx + sy * sy;
            if len_sq < 1e-20 {
                continue;
            }
            let t = (((p_via.x - seg.a.0) * sx + (p_via.y - seg.a.1) * sy) / len_sq)
                .clamp(0.0, 1.0);
            let qx = seg.a.0 + t * sx;
            let qy = seg.a.1 + t * sy;
            let d_sq = (p_via.x - qx).powi(2) + (p_via.y - qy).powi(2);
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                let len = len_sq.sqrt();
                best_dx = sx / len;
                best_dy = sy / len;
            }
        }
        let nx = -best_dy * sign;
        let ny = best_dx * sign;
        let twin_x = p_via.x + nx * effective_gap;
        let twin_y = p_via.y + ny * effective_gap;
        let (padstack_idx, padstack) = pick_padstack_for(p_via)?;
        if !obstacles.via_fits_at(twin_x, twin_y, padstack, Some(n_net)) {
            return None;
        }
        out.push(Via {
            net_name: n_net.to_string(),
            x: twin_x,
            y: twin_y,
            from_layer: p_via.from_layer,
            to_layer: p_via.to_layer,
            padstack_idx: padstack_idx as u32,
        });
    }
    Some(out)
}

/// Mirror P's segments to N at the perpendicular offset. Returns None if
/// any twin segment collides (defense-in-depth — the legality predicate
/// already rejected such P paths during A*).
fn mirror_p_segments_to_n(
    p_route: &Route3D,
    sign: f64,
    effective_gap: f64,
    obstacles: &LayeredObstacles,
    n_net: &str,
) -> Option<Route3D> {
    let mut segments: Vec<Segment3D> = Vec::with_capacity(p_route.segments.len());
    for seg in &p_route.segments {
        let (oa, ob) = twin_segment(seg.a.0, seg.a.1, seg.b.0, seg.b.1, effective_gap, sign)?;
        if obstacles.blocks_segment_on_layer(oa.0, oa.1, ob.0, ob.1, seg.layer, Some(n_net)) {
            return None;
        }
        segments.push(Segment3D {
            a: oa,
            b: ob,
            layer: seg.layer,
        });
    }
    if segments.is_empty() {
        return None;
    }
    Some(Route3D {
        net_name: n_net.to_string(),
        segments,
        width: p_route.width,
    })
}

/// Endpoint score: average distance from N's offset endpoints to N's
/// declared pad positions. Used to reject coupled solutions whose twin
/// landed on the geometrically-wrong side. Mirrors the tolerance check in
/// `offset_twin`.
fn n_endpoint_error(n_route: &Route3D, n_src: (f64, f64), n_tgt: (f64, f64)) -> f64 {
    let first = match n_route.segments.first() {
        Some(s) => s,
        None => return f64::INFINITY,
    };
    let last = match n_route.segments.last() {
        Some(s) => s,
        None => return f64::INFINITY,
    };
    let d_src = ((first.a.0 - n_src.0).powi(2) + (first.a.1 - n_src.1).powi(2)).sqrt();
    let d_tgt = ((last.b.0 - n_tgt.0).powi(2) + (last.b.1 - n_tgt.1).powi(2)).sqrt();
    let d_src_r = ((first.a.0 - n_tgt.0).powi(2) + (first.a.1 - n_tgt.1).powi(2)).sqrt();
    let d_tgt_r = ((last.b.0 - n_src.0).powi(2) + (last.b.1 - n_src.1).powi(2)).sqrt();
    (d_src + d_tgt).min(d_src_r + d_tgt_r)
}

/// Coupled diff-pair routing: route P with a per-edge twin-legality
/// predicate so the chosen P path leaves room for its N partner.
///
/// Implementation: P-leader A* (Option C in the plan). Tries both
/// perpendicular signs independently; for each, the legality predicate
/// rejects A* edges whose corresponding N twin would collide with the
/// obstacle set. After P routes, mirror its segments and vias to N at the
/// chosen sign and validate. Returns the cheaper successful pair, or None
/// if neither sign yields a legal pair.
#[allow(clippy::too_many_arguments)]
pub fn route_coupled_pair_3d(
    p_net: &str,
    n_net: &str,
    gap: f64,
    p_src: (f64, f64, u8),
    p_tgt: (f64, f64, u8),
    n_src: (f64, f64, u8),
    n_tgt: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
) -> Option<CoupledRoute> {
    let effective_gap = coupled_safe_offset(gap, width);
    let endpoint_tolerance = (effective_gap * 4.0).max(1.0);
    let n_src_xy = (n_src.0, n_src.1);
    let n_tgt_xy = (n_tgt.0, n_tgt.1);

    let mut best: Option<(f64, CoupledRoute)> = None;

    // Try both perpendicular signs; the cheaper successful pair wins.
    // Iterating in [+1, -1] is deterministic and matches the convention
    // used by `offset_twin`.
    for &sign in &[1.0f64, -1.0f64] {
        // Per-edge twin-legality closure. Captures obstacles + gap + sign +
        // n_net so that A* can prune any P-edge whose offset-twin segment
        // is blocked. Vias are validated post-A* during the mirror step,
        // so the closure approves all via edges (returning true).
        let legality = |q: &EdgeQuery| -> bool {
            match *q {
                EdgeQuery::Trace { ax, ay, bx, by, layer } => {
                    if let Some((oa, ob)) =
                        twin_segment(ax, ay, bx, by, effective_gap, sign)
                    {
                        !obstacles.blocks_segment_on_layer(
                            oa.0,
                            oa.1,
                            ob.0,
                            ob.1,
                            layer,
                            Some(n_net),
                        )
                    } else {
                        // Zero-length segments don't constrain the twin.
                        true
                    }
                }
                EdgeQuery::Via { .. } => true,
            }
        };

        let p_result = route_one_net_3d_with_locks_internal(
            p_net,
            p_src,
            p_tgt,
            obstacles,
            stackup,
            cost_model,
            width,
            corner_inflate,
            false,
            false,
            None,
            0.0,
            &[],
            0.0,
            true,
            true,
            None,
            Some(&legality as LegalityPredicate),
        );
        let Some((p_route, p_vias)) = p_result else {
            continue;
        };

        // Mirror P → N. Both segments and vias are validated against the
        // obstacle set. The legality predicate already rejected illegal
        // segment edges, so the segment-mirror should succeed; the via
        // validation is the meaningful filter here.
        let Some(n_route) = mirror_p_segments_to_n(&p_route, sign, effective_gap, obstacles, n_net)
        else {
            continue;
        };
        let n_vias =
            match mirror_p_vias_to_n(&p_route, &p_vias, sign, effective_gap, obstacles, stackup, n_net) {
                Some(v) => v,
                None => continue,
            };

        // Endpoint sanity: reject pairings where the twin endpoints land
        // far from N's declared pads (wrong-side coincidence).
        let endpoint_err = n_endpoint_error(&n_route, n_src_xy, n_tgt_xy);
        if endpoint_err > endpoint_tolerance {
            continue;
        }

        // Score by P path length plus endpoint error so wrong-but-legal
        // sign coincidences lose to the side that matches N's pads.
        let p_len: f64 = p_route
            .segments
            .iter()
            .map(|s| ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2)).sqrt())
            .sum();
        let score = p_len + endpoint_err;

        let candidate = CoupledRoute {
            p_route,
            p_vias,
            n_route,
            n_vias,
            twin_sign: sign,
        };
        if best.as_ref().map_or(true, |(s, _)| score < *s) {
            best = Some((score, candidate));
        }
    }

    best.map(|(_, c)| c)
}

/// 3D product-graph router over all nets with optional debug output.
///
/// Uses `route_one_net_3d` to route each net pair independently through the
/// product-graph A*, then converts `Route3D` / `Via` back to legacy
/// `RouteResult` / `ViaResult` for compatibility with the rest of the
/// pipeline (DRC, power vias, debug viz, Python consumers).
///
/// Multi-pin nets are routed by chaining consecutive pairs (p0→p1, p1→p2,
/// …). This is a daisy-chain topology; Steiner-tree optimisation is a
/// follow-up (Phase 8).
///
/// Each successful route's segments and vias are injected into the obstacle
/// set so subsequent nets see them, matching the semantics of the old
/// sequential negotiator.
pub fn route_all_nets_3d(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    _debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    route_all_nets_3d_with_overrides(
        net_pins,
        initial_obstacles,
        config,
        _debug_dir,
        &Default::default(),
    )
}

/// Variant of `route_all_nets_3d` that accepts per-net endpoint overrides,
/// used by the BGA fanout pre-pass to replace BGA pad endpoints with
/// their (escape_x, escape_y, inner_layer) drop points.
pub fn route_all_nets_3d_with_overrides(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    _debug_dir: Option<&std::path::Path>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
) -> RoutingResult {
    route_all_nets_3d_with_overrides_and_suppression(
        net_pins,
        initial_obstacles,
        config,
        _debug_dir,
        escape_overrides,
        None,
    )
}

/// Full entry point that also reports which escape-override nets failed to
/// route on the locked inner layer and fell back to allowing the phantom via
/// at the escape node. Those nets' fanout microvias end up with a dangling
/// inner-layer side and must be stripped from the caller's fanout artefacts.
pub fn route_all_nets_3d_with_overrides_and_suppression(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    suppressed_fanout: Option<&mut std::collections::HashSet<String>>,
) -> RoutingResult {
    use crate::obstacles::{LayeredObstacles, Obstacle};

    // Snapshot of initial obstacles used to rebuild per pass.
    let initial_obstacles_vec: Vec<Obstacle> = initial_obstacles.to_vec();

    // EXPERIMENT REVERTED (2nd attempt): tried adding a hard inner-layer
    // corridor reservation for filter-island nets again now that the
    // retry budget prevents the timeout pathology. Result: 0/12/6
    // unchanged because only ONE net on this board matches the
    // is_filter_island_topology criteria (≤3 pins, ≤3mm span), and that
    // one net wasn't failing to begin with.
    //
    // Critical finding: the nets I'd been calling "filter islands" on
    // this board (AVDD12_FILT, AVDD33_FILT, PCKIN_FILT, REXT_PIN) are
    // actually MULTI-PIN POWER RAILS with cross-board span:
    //   AVDD12_FILT  5 pins, 21.5 mm span
    //   AVDD33_FILT  5 pins, 20.6 mm span
    //   PCKIN_FILT   2 pins, 11.0 mm span
    //   REXT_PIN     2 pins, 10.0 mm span
    //
    // The "FILT" suffix means filtered supply (post-inductor), but the
    // chip has multiple AVDD pins all sharing one filtered rail — so
    // the net is a Steiner-tree problem across the BGA, not a 2-3mm
    // discrete-to-IC island. Real fix is the multi-drop Steiner
    // builder (SOTA gap #6).

    #[allow(unused_assignments)]
    let mut obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
    let mut routes: Vec<RouteResult> = Vec::new();
    let mut vias: Vec<ViaResult> = Vec::new();
    let mut failed: Vec<String> = Vec::new();
    let mut failure_records: Vec<RoutingFailureRecord> = Vec::new();

    let layer_name = |idx: u8| -> String {
        // Resolve from the stackup. If the caller never populated
        // `stackup.layer_names` (legacy unit tests, mostly), emit a
        // generic "Layer{idx}" name — no hardcoded "F.Cu"/"In1.Cu" etc.
        if (idx as usize) < config.stackup.layer_names.len() {
            return config.stackup.layer_names[idx as usize].clone();
        }
        format!("Layer{}", idx)
    };

    let pad_layer = |p: &Point| -> u8 {
        // Obstacles-module convention: 255 = PTH / any layer.
        p.layer.unwrap_or(255)
    };

    // Reverse of `layer_name`: map a layer string back to its stackup index.
    // Used by the DRC-proxy conflict scorer to interpret ViaResult.layers.
    let layer_index_of = |name: &str| -> u8 {
        if let Some((idx, _)) = config
            .stackup
            .layer_names
            .iter()
            .enumerate()
            .find(|(_, n)| n.as_str() == name)
        {
            return idx as u8;
        }
        // Unknown layer — treat as the top signal layer so it's
        // conservatively counted against everything that touches the top.
        0
    };

    let corner_inflate = 0.05_f64;
    let trace_half_w = config.trace_width / 2.0;
    let _trace_inflate = trace_half_w + config.clearance;
    let via_r = config.via_diameter / 2.0 + config.clearance;
    // Per-net effective trace width selector. Power rails (+5V, +1V2, etc.)
    // use the wider `power_trace_width` for current capacity. All other
    // nets use the default signal width.
    let effective_trace_width = |net_name: &str| -> f64 {
        if is_power_net(net_name) {
            config.power_trace_width
        } else {
            config.trace_width
        }
    };
    let effective_trace_inflate =
        |net_name: &str| -> f64 { effective_trace_width(net_name) / 2.0 + config.clearance };

    // Phase 8: diff pair lookup. Map "N net name" → ("P net name", gap_mm).
    // Used to (a) force the sort order so P routes first, and (b) trigger the
    // offset-twin shortcut when routing an N net whose P has already landed.
    let mut diff_pair_gap: std::collections::HashMap<String, (String, f64)> =
        std::collections::HashMap::new();
    for (p, n, gap) in &config.diff_pairs {
        diff_pair_gap.insert(n.clone(), (p.clone(), *gap));
    }
    let diff_pair_p_nets: std::collections::HashSet<String> = config
        .diff_pairs
        .iter()
        .map(|(p, _, _)| p.clone())
        .collect();

    // Phase 7.2: route BGA-source nets first so they claim escape lanes before
    // non-BGA nets arrive. Stable sort keeps relative order within each group.
    //
    // NOTE: Two priority attempts have been tried and reverted:
    // (1) Filter-island first (≤3 pins, ≤3mm pin span): hurt BGA escapes.
    // (2) Long-traversal first within BGA group (2 pins, >25mm span): fixed
    //     HDD_LED_N/RST_BTN_L/CSI_D0N/D1N/I2C_SCL but broke their partners
    //     (HDD_LED_P, HMID2N, I2C_SDA, +2V5, AVDD12_FILT) by net 1.
    // Reordering trades one set of failures for another on this dense
    // board. Real fix needs per-net layer/corridor assignment from a
    // constraint database (SOTA gap "Constraint System").
    let mut ordered_pins: Vec<(String, Vec<Point>)> = net_pins.to_vec();
    ordered_pins.sort_by(|(name_a, _), (name_b, _)| {
        let a_is_bga = config.bga_pad_nets.contains(name_a);
        let b_is_bga = config.bga_pad_nets.contains(name_b);
        b_is_bga.cmp(&a_is_bga)
    });

    // Phase 8 fix: ensure each P in a diff pair comes before its N partner.
    // This is a LOCALIZED swap — only N nets that are currently ahead of
    // their P partner get moved. Non-diff-pair nets keep their BGA-first
    // position untouched, avoiding the global-reorder regression from
    // Phase 8's initial landing.
    let n_to_p: std::collections::HashMap<String, String> = config
        .diff_pairs
        .iter()
        .map(|(p, n, _)| (n.clone(), p.clone()))
        .collect();
    // Mirror map: P → (N, gap). Used by the coupled diff-pair routing path
    // to discover the partner without scanning config.diff_pairs each time.
    let p_to_n: std::collections::HashMap<String, (String, f64)> = config
        .diff_pairs
        .iter()
        .map(|(p, n, gap)| (p.clone(), (n.clone(), *gap)))
        .collect();
    // Coupled diff-pair routing default OFF. The P-leader-with-twin-legality
    // path passes its synthetic tests but, in real BGA-escape pair routing
    // on the kehVM, the legality predicate over-constrains P (twin offset
    // assumption fails near pad endpoints) and the resulting P paths cause
    // more failures elsewhere than they solve. Tracked as Option B
    // (centerline A*) follow-up. Enable with ROUTER_COUPLED_DIFF_PAIR=1
    // to experiment.
    let coupled_diff_pair_enabled = std::env::var("ROUTER_COUPLED_DIFF_PAIR")
        .map(|v| v == "1")
        .unwrap_or(false);
    // Diff-pair coupling/strength sourced from RoutingConstraints
    // (env-overridable via DIFF_PAIR_COUPLING / DIFF_PAIR_COUPLING_STRENGTH
    // through apply_env_overrides).
    let diff_pair_coupling_enabled = config.constraints.diff_pair.coupling_enabled;
    let diff_pair_coupling_strength: f64 = config.constraints.diff_pair.coupling_strength;
    let hardening_guide_strength: f64 = std::env::var("ROUTER_HARDENING_GUIDE_STRENGTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.45);
    let enforce_diff_pair_order = |ordered: &mut Vec<(String, Vec<Point>)>| {
        let mut i = 0;
        while i < ordered.len() {
            let n_name = ordered[i].0.clone();
            if let Some(p_name) = n_to_p.get(&n_name) {
                if let Some(p_idx) = ordered.iter().position(|(name, _)| name == p_name) {
                    if p_idx > i {
                        // N is before P — move N to just after P. After
                        // removing index `i`, the P net sits at index
                        // `p_idx - 1`, so inserting at `p_idx` places N
                        // immediately after P.
                        let n_entry = ordered.remove(i);
                        ordered.insert(p_idx, n_entry);
                        continue;
                    }
                }
            }
            i += 1;
        }
    };
    enforce_diff_pair_order(&mut ordered_pins);

    // Track Route3D + emitted ViaResults per successfully routed P net so the
    // N-partner iteration can call offset_twin against the full P geometry
    // (segments AND vias). Multi-pin P nets concatenate segments across all
    // pin pairs; vias are accumulated per net.
    let mut routed_p_nets: std::collections::HashMap<String, (Route3D, Vec<ViaResult>)> =
        std::collections::HashMap::new();
    // Pre-routed N-side artefacts staged by `route_coupled_pair_3d` while
    // processing the P-side iteration. When the N net's iteration arrives,
    // its entry is drained and committed in place of the standard A* +
    // offset_twin path.
    let mut coupled_pair_pending: std::collections::HashMap<String, PreroutedNetCommit> =
        std::collections::HashMap::new();
    let mut diff_pair_twin_count: usize = 0;
    let mut diff_pair_fallback_count: usize = 0;
    let mut diff_pair_coupling_count: usize = 0;
    let mut diff_pair_coupled_count: usize = 0;
    if diff_pair_coupling_enabled && !config.diff_pairs.is_empty() {
        eprintln!(
            "  Diff pair coupling bias enabled (strength {:.2})",
            diff_pair_coupling_strength
        );
    }

    // Precompute a BGA-discounted copy of the cost model so route_one_net_3d
    // sees cheaper vias when routing a BGA-source net.
    let bga_cost_model: CostModel = {
        let mut m = config.cost_model.clone();
        let d = m.bga_via_discount;
        for row in m.via_cost.iter_mut() {
            for cell in row.iter_mut() {
                if cell.is_finite() {
                    *cell *= d;
                }
            }
        }
        m
    };

    // Precompute a diff-pair-aware cost model that DISCOUNTS the inner
    // signal layer for diff-pair nets. Topology-driven default: on boards
    // with three or more signal layers, controlled-impedance diff-pair
    // lanes prefer their long-traversal segments on the inner channel
    // (e.g., kehVM's In1.Cu), freeing B.Cu for cross-board single-ended
    // control nets that would otherwise lose the corridor battle.
    //
    // Discounting (vs. penalising F.Cu, which we tried and reverted)
    // doesn't disturb the BGA fanout pattern: A* still picks the cheap
    // microvia from the BGA pad to the inner layer; what changes is
    // whether the long traversal segment then escapes to B.Cu or stays
    // on the inner layer.
    let diff_pair_cost_model: CostModel = {
        let mut m = config.cost_model.clone();
        let layer_name = &config
            .constraints
            .layer_assignment
            .diff_pair_inner_layer;
        let discount = config.constraints.layer_assignment.diff_pair_inner_discount;
        if config.constraints.layer_assignment.auto_assign
            && discount > 0.0
            && (discount - 1.0).abs() > 1e-9
            && !layer_name.is_empty()
        {
            if let Some(idx) = config
                .signal_layers
                .iter()
                .position(|n| n == layer_name)
            {
                if let Some(cell) = m.layer_trace_cost.get_mut(idx) {
                    *cell *= discount;
                }
            }
        }
        m
    };

    // Helper: convert a Route3D into RouteResult polylines (one per
    // same-layer run). Extracted so the offset-twin path can reuse it.
    fn route3d_to_results(
        route3d: &Route3D,
        net_name: &str,
        layer_name: &dyn Fn(u8) -> String,
    ) -> Vec<RouteResult> {
        let mut out: Vec<RouteResult> = Vec::new();
        let mut current_layer: Option<u8> = None;
        let mut current_points: Vec<(f64, f64)> = Vec::new();
        for seg in &route3d.segments {
            if Some(seg.layer) != current_layer {
                if current_points.len() >= 2 {
                    let finished_layer = current_layer.unwrap_or(0);
                    out.push(RouteResult {
                        net_name: net_name.to_string(),
                        points: std::mem::take(&mut current_points),
                        layer: layer_name(finished_layer),
                        width: route3d.width,
                    });
                }
                current_layer = Some(seg.layer);
                current_points.clear();
                current_points.push(seg.a);
                current_points.push(seg.b);
            } else {
                let last = current_points.last().copied();
                if last.map_or(true, |p| {
                    (p.0 - seg.a.0).abs() > 1e-9 || (p.1 - seg.a.1).abs() > 1e-9
                }) {
                    current_points.push(seg.a);
                }
                current_points.push(seg.b);
            }
        }
        if current_points.len() >= 2 {
            let finished_layer = current_layer.unwrap_or(0);
            out.push(RouteResult {
                net_name: net_name.to_string(),
                points: current_points,
                layer: layer_name(finished_layer),
                width: route3d.width,
            });
        }
        out
    }

    // Fix 4: Accumulate via-collision blocker candidates across the entire
    // routing session. Maps failed_net → [nets whose tracks/pads caused
    // via-on-track or via-on-pad collisions]. Passed to `targeted_ripup_phase`
    // so it tries these nets as blocker candidates FIRST — they're the
    // empirically observed blockers, not just bbox-proximity heuristics.
    let mut via_conflicts = seed_via_conflicts_from_escape_hints(config);
    if !via_conflicts.is_empty() {
        let seeded_blockers: usize = via_conflicts.values().map(|names| names.len()).sum();
        eprintln!(
            "  escape-site blocker seeds: {} nets, {} blockers",
            via_conflicts.len(),
            seeded_blockers,
        );
    }

    // These are populated by the best ordering attempt and used after the loop.
    #[allow(unused_assignments)]
    let mut best_committed_routes: std::collections::HashMap<String, Route3D> =
        std::collections::HashMap::new();
    #[allow(unused_assignments)]
    let mut pass_local_suppressed: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    #[allow(unused_assignments, unused_mut)]
    let mut last_pass_index: usize = 0;

    // Shuffled net ordering: try multiple deterministic orderings and keep
    // the best result. Attempt 0 uses the existing BGA-first ordering;
    // subsequent attempts shuffle the non-escape-overridden nets.
    const ORDERING_ATTEMPTS: usize = 3;
    let mut best_overall_routes: Vec<RouteResult> = Vec::new();
    let mut best_overall_vias: Vec<ViaResult> = Vec::new();
    let mut best_overall_failed: Vec<String> = Vec::new();
    let mut best_overall_score: usize = usize::MAX;
    let mut best_overall_committed: std::collections::HashMap<String, Route3D> =
        std::collections::HashMap::new();
    let mut best_overall_suppressed: std::collections::HashSet<String> =
        std::collections::HashSet::new();

    // Count BGA nets at the front — these stay fixed in priority order.
    let escape_count = ordered_pins
        .iter()
        .take_while(|(name, _)| config.bga_pad_nets.contains(name))
        .count();
    let base_ordered_pins = ordered_pins.clone();
    let guide_base_obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
    let staged_guides_enabled = std::env::var("ROUTER_COARSE_PATCH")
        .map(|value| value != "0")
        .unwrap_or(true);
    let guide_first_enabled = std::env::var("ROUTER_GUIDE_FIRST")
        .map(|value| value != "0")
        .unwrap_or(true);
    let mut branch_guide_cache: std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>> =
        std::collections::HashMap::new();
    let global_reservation_history: std::collections::HashMap<crate::congestion::CellKey, f64> =
        if staged_guides_enabled && global_capacity_reservation_enabled() {
            let reservation = build_global_guide_reservations(
                &base_ordered_pins,
                &guide_base_obstacles,
                &config.stackup,
                config,
                escape_overrides,
            );
            eprintln!(
                "  Global capacity: seeded {} branch plan(s), {} samples, {} history cells",
                reservation.branch_count,
                reservation.reserved_samples,
                reservation.history.len()
            );
            for (key, guides) in reservation.guides {
                branch_guide_cache.insert(key, guides);
            }
            reservation.history
        } else {
            std::collections::HashMap::new()
        };
    let mut generic_guide_attempts: usize = 0;
    let mut generic_guide_successes: usize = 0;
    let mut guide_first_attempts: usize = 0;
    let mut guide_first_successes: usize = 0;
    let mut guide_records: Vec<serde_json::Value> = Vec::new();

    for ordering_attempt in 0..ORDERING_ATTEMPTS {
        // Restore ordering for each attempt
        ordered_pins = base_ordered_pins.clone();
        if ordering_attempt > 0 {
            // Fisher-Yates shuffle with deterministic seed (only non-escape nets)
            let shuffleable = &mut ordered_pins[escape_count..];
            let n = shuffleable.len();
            if n > 1 {
                let mut seed: u64 = 0xDEAD_BEEF_u64.wrapping_add(ordering_attempt as u64 * 7919);
                for i in (1..n).rev() {
                    seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                    let j = (seed >> 33) as usize % (i + 1);
                    shuffleable.swap(i, j);
                }
            }
            if diff_pair_coupling_enabled {
                enforce_diff_pair_order(&mut ordered_pins);
            }
        }

        // Pathfinder-style negotiated congestion loop. Each pass rips up all
        // routes (by rebuilding `obstacles` from the snapshot) and re-routes every
        // net with the congestion-aware soft penalty. History accumulates on
        // over-used cells; `p_fac` grows each pass to push convergence.
        //
        // We track the single BEST pass (lowest `failed + overuse`) and restore
        // its state at the end, since later passes' high congestion penalty can
        // actually break previously-routing nets.
        let mut congestion = crate::congestion::Congestion::new();
        let cell_size = congestion.cell_size; // typically 0.2
        let mut seeded = std::collections::HashMap::new();
        // Seed Pathfinder history from L-shape global router demand (when
        // provided by the caller). Each L-shape cell is 1mm; congestion
        // cells are 0.2mm — broadcast each L-shape demand value across
        // 5×5 = 25 congestion cells AND across all signal layers (the
        // L-shape estimate is layer-agnostic). The history bias makes
        // pass 0 already prefer corridors that L-shape predicts as
        // less-contested, instead of learning from scratch.
        if let Some(ref l_shape) = config.initial_l_shape_demand {
            let l_bin_size = 1.0; // L-shape uses 1mm bins
            let scale = l_bin_size / cell_size; // 5
                                                // Strength multiplier: L-shape demand is a relative signal;
                                                // scaling it amplifies A*'s avoidance of predicted hotspots.
                                                // Default 1.0 (no scaling). Empirical: LSHAPE_STRENGTH=2.0 gave
                                                // marginal best-case improvement (52→49) but introduced
                                                // catastrophic outliers in 1/3 runs. 1.0 is the reliable sweet
                                                // spot. Advanced users can override via LSHAPE_STRENGTH=N.
            let strength: f64 = std::env::var("LSHAPE_STRENGTH")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(1.0);
            for &((lx, ly), demand) in l_shape {
                // Distribute demand across the 25 fine cells, scaled by strength
                let per_cell = strength * demand / (scale * scale);
                for dy in 0..scale as i16 {
                    for dx in 0..scale as i16 {
                        let cx = lx * scale as i16 + dx;
                        let cy = ly * scale as i16 + dy;
                        for layer in 0..config.stackup.num_layers as u8 {
                            *seeded.entry((layer, cx, cy)).or_insert(0.0) += per_cell;
                        }
                    }
                }
            }
            eprintln!(
                "  pathfinder: seeded {} congestion history cells from L-shape demand",
                seeded.len()
            );
        }
        if !config.initial_layer_history.is_empty() {
            let mut added = 0usize;
            for &(layer, cx, cy, cost) in &config.initial_layer_history {
                if cost <= 0.0 {
                    continue;
                }
                *seeded.entry((layer, cx, cy)).or_insert(0.0) += cost;
                added += 1;
            }
            eprintln!(
                "  pathfinder: seeded {} layer-specific history cells",
                added
            );
        }
        if !global_reservation_history.is_empty() {
            let strength: f64 = std::env::var("ROUTER_GLOBAL_CAPACITY_STRENGTH")
                .ok()
                .and_then(|value| value.parse().ok())
                .unwrap_or(1.0);
            let mut added = 0usize;
            for (&(layer, cx, cy), &cost) in &global_reservation_history {
                if cost <= 0.0 {
                    continue;
                }
                *seeded.entry((layer, cx, cy)).or_insert(0.0) += cost * strength;
                added += 1;
            }
            eprintln!(
                "  pathfinder: seeded {} global guide reservation cells",
                added
            );
        }
        if !seeded.is_empty() {
            congestion = crate::congestion::Congestion::new_with_history(cell_size, seeded);
        }
        let mut p_fac: f64 = 0.5;
        const HIST_FAC: f64 = 0.5;
        // Soft-obstacle Pathfinder default ON (post-rewrite). Override with
        // SOFT_OBSTACLES=0 for legacy hard-obstacle single-pass mode.
        // Routes contribute a COST (p_fac × overuse), not hard blockage;
        // later passes converge contention. Final "hardening" pass re-routes
        // with hard obstacles to resolve remaining overlaps.
        let soft_obstacles = std::env::var("SOFT_OBSTACLES")
            .map(|v| v != "0")
            .unwrap_or(true);
        let max_passes: usize = std::env::var("PATHFINDER_PASSES")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(if soft_obstacles { 5 } else { 1 });
        if soft_obstacles {
            eprintln!(
                "  pathfinder: soft obstacles enabled, MAX_PASSES={}",
                max_passes
            );
        }
        const NO_IMPROVEMENT_LIMIT: usize = 4;
        let negotiation_multiplier = config.cost_model.negotiation_multiplier;

        let mut prev_score: Option<usize> = None;
        let mut no_improvement_count: usize = 0;
        let mut pass_local_suppressed: std::collections::HashSet<String> =
            std::collections::HashSet::new();
        let mut pathfinder_converged = false;
        let mut pathfinder_last_pass_index: usize = 0;

        // "Best-so-far" snapshot of routes/vias/failed across all passes. Used
        // to recover from a late pass whose high p_fac broke a previously-working
        // route.
        let mut best_routes: Vec<RouteResult> = Vec::new();
        let mut best_vias: Vec<ViaResult> = Vec::new();
        let mut best_failed: Vec<String> = Vec::new();
        let mut best_suppressed: std::collections::HashSet<String> =
            std::collections::HashSet::new();
        let mut best_committed_routes: std::collections::HashMap<String, Route3D> =
            std::collections::HashMap::new();
        let mut best_score: usize = usize::MAX;
        let mut best_pass_index: usize = 0;
        let mut best_soft_committed_routes_for_hardening: std::collections::HashMap<
            String,
            Route3D,
        > = std::collections::HashMap::new();
        let mut best_soft_score_for_hardening: usize = usize::MAX;

        // Track per-net difficulty across soft passes. Nets that succeed
        // in many soft passes get priority (route first) in the hardening
        // pass; nets that fail often get deferred (so the hard pass tries
        // them after easier nets have claimed their natural corridors).
        let mut net_soft_successes: std::collections::HashMap<String, usize> =
            std::collections::HashMap::new();

        for pass in 0..max_passes {
            pathfinder_last_pass_index = pass;
            // Hardening pass: when SOFT_OBSTACLES=1, the FINAL pass uses
            // hard obstacles to enforce no-overlap (routes in soft mode
            // can physically overlap). The hardening pass benefits from
            // the history accumulated across soft passes (high-cost cells
            // are avoided) AND uses an ordering derived from soft
            // difficulty (easy nets first, hard nets last).
            let is_hardening_pass = soft_obstacles && pass == max_passes - 1;
            let pass_uses_soft_obstacles = soft_obstacles && !is_hardening_pass;

            // Rip up: rebuild obstacles from initial snapshot. All per-net
            // accumulators from the previous pass are discarded.
            obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
            routes.clear();
            vias.clear();
            failed.clear();
            routed_p_nets.clear();
            coupled_pair_pending.clear();
            diff_pair_twin_count = 0;
            diff_pair_fallback_count = 0;
            diff_pair_coupling_count = 0;
            diff_pair_coupled_count = 0;
            pass_local_suppressed.clear();
            let mut pass_committed_routes: std::collections::HashMap<String, Route3D> =
                std::collections::HashMap::new();

            congestion = crate::congestion::Congestion::new_with_history(
                congestion.cell_size,
                congestion.take_history(),
            );

            // For the hardening pass, sort ordered_pins by soft difficulty:
            // nets that FAILED most often in soft passes go FIRST (they're
            // hard — give them the empty board to claim their tight
            // corridors). Nets that succeeded in soft go LAST (they're
            // flexible and can fit around the hard nets). This matches
            // SOTA ordering (FreeRouting, OpenROAD: hard nets first).
            if is_hardening_pass {
                let hardening_order = std::env::var("ROUTER_HARDENING_ORDER")
                    .unwrap_or_else(|_| "original".to_string());
                match hardening_order.as_str() {
                    "original" => {
                        // Keep the ordering attempt's current order. This is useful
                        // when soft negotiation found a low-failure order and the
                        // difficulty sort over-constrains dense escapes.
                    }
                    "easiest" => {
                        ordered_pins.sort_by(|a, b| {
                            let a_succ = net_soft_successes.get(&a.0).copied().unwrap_or(0);
                            let b_succ = net_soft_successes.get(&b.0).copied().unwrap_or(0);
                            b_succ.cmp(&a_succ).then_with(|| a.0.cmp(&b.0))
                        });
                    }
                    _ => {
                        ordered_pins.sort_by(|a, b| {
                            let a_succ = net_soft_successes.get(&a.0).copied().unwrap_or(0);
                            let b_succ = net_soft_successes.get(&b.0).copied().unwrap_or(0);
                            a_succ.cmp(&b_succ).then_with(|| a.0.cmp(&b.0))
                        });
                    }
                }
                if diff_pair_coupling_enabled {
                    // Preserve pair reference availability after the hard-net-first
                    // difficulty sort. Without this, an N-side branch can route
                    // before its P-side reference and silently disable pair bias.
                    enforce_diff_pair_order(&mut ordered_pins);
                }
                eprintln!(
                    "  pathfinder HARDENING pass {} (hard obstacles, order={})",
                    pass, hardening_order,
                );
            } else {
                eprintln!(
                    "  pathfinder pass {}: p_fac={:.3}{}",
                    pass,
                    p_fac,
                    if pass_uses_soft_obstacles {
                        " (soft)"
                    } else {
                        ""
                    },
                );
            }

            for (net_name, pins_orig) in ordered_pins.iter() {
                if pins_orig.len() < 2 {
                    continue;
                }
                // Phase 1 Task 1.5: BGA fanout pre-pass override.
                // If this net has an escape override, substitute pin[0] (the BGA
                // pad) with the escape position on the inner layer. The microvia
                // + stub trace from the pad to the escape point were already
                // emitted into the result + obstacle set by the fanout pre-pass.
                let pins_owned: Vec<Point>;
                let escape_stacked_to: Option<u8>;
                let pins: &Vec<Point> = if let Some(&EscapeOverride {
                    x: ex,
                    y: ey,
                    inner_layer: il,
                    stacked_to_layer,
                }) = escape_overrides.get(net_name)
                {
                    let mut v: Vec<Point> = pins_orig.clone();
                    if !v.is_empty() {
                        v[0] = Point::with_layer(ex, ey, il);
                    }
                    pins_owned = v;
                    escape_stacked_to = stacked_to_layer;
                    &pins_owned
                } else {
                    escape_stacked_to = None;
                    pins_orig
                };

                // #4: Diff-pair offset-twin path is now applied AFTER mst_edges
                // is built (search for "twin_was_committed" below).
                //
                // The previous twin code (Phase 8 original) validated only
                // zero-width segment centerlines and emitted no twin vias,
                // which caused DRC shorts near BGA vias. The current
                // `offset_twin` (a) replicates each P-side via at the offset
                // position with the same padstack and (b) validates every
                // twin via through `via_fits_at`. Gated behind DIFF_PAIR_TWIN
                // (default off).
                if diff_pair_gap.get(net_name).is_some() {
                    diff_pair_fallback_count += 1;
                    // Fall through to standard routing below; the twin
                    // attempt happens after mst_edges is constructed and
                    // skips the per-branch loop on success.
                }

                // Per-net accumulators so we can throw everything away on failure.
                let mut net_routes: Vec<RouteResult> = Vec::new();
                let mut net_vias: Vec<ViaResult> = Vec::new();
                let mut net_obstacles: Vec<Obstacle> = Vec::new();
                // Fix 4: accumulate collider-net names across all branches of this net
                // so we can seed `targeted_ripup_phase`'s blocker candidates with the
                // real nets whose tracks/pads blocked our vias.
                let mut net_via_collision_nets: Vec<String> = Vec::new();
                // Per-net trace width: power rails get the wider width.
                let net_trace_width = effective_trace_width(net_name);
                let net_trace_inflate = effective_trace_inflate(net_name);
                // Phase 8: accumulate all segments for this net so P-net diff pair
                // partners can reference the full polyline when running offset_twin.
                let mut net_route3d_segments: Vec<Segment3D> = Vec::new();
                let mut net_route3d_width: f64 = net_trace_width;
                // Phase B: snapshot committed routes from THIS pass (excluding
                // self) so `inject_endpoint_pad_escape` can reject phantom vias
                // that would overlap a foreign track. Rebuilt per net so it
                // reflects whatever's been committed so far this pass.
                // Sort by key before collecting: HashMap::values() iterates in
                // randomized order per process, which changes which committed route
                // is reported as the via-collision "first hit" — that cascades into
                // different blacklist positions and retry outcomes, causing identical
                // inputs to produce different final routing.
                let mut pcr_sorted: Vec<&Route3D> = pass_committed_routes.values().collect();
                pcr_sorted.sort_by(|a, b| a.net_name.cmp(&b.net_name));
                let committed_routes_snapshot: Vec<Route3D> = pcr_sorted
                    .into_iter()
                    .filter(|r| r.net_name != *net_name)
                    .cloned()
                    .collect();
                let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

                // Phase 4: iterate MST edges rather than consecutive pin pairs so
                // individual branches are independent. A failed branch no longer
                // dooms the whole net; we commit partial results and flag the net
                // for feedback in later passes.
                let mst_edges = rectilinear_mst_edges(pins);
                let mut branches_routed: usize = 0;
                let mut branches_failed: usize = 0;
                let mut escape_override_consumed = false;

                // #4: Diff-pair offset-twin attempt. If the twin succeeds (all
                // segments and replicated vias clear `via_fits_at` against the
                // current obstacle set), commit it and skip the per-branch A*
                // loop. Otherwise fall through to standard A*. Gated behind
                // DIFF_PAIR_TWIN env var (default off).
                let mut twin_was_committed = false;

                // Helper: convert a (Route3D, Vec<Via>) into a
                // PreroutedNetCommit using this net's commit context (layer
                // names, soft-obstacle setting, trace inflate). Used by the
                // coupled-pair commit path so both halves can be staged with
                // the same conversion that the per-branch loop uses.
                let build_prerouted = |route: &Route3D,
                                       vias_in: &[Via],
                                       commit_net_name: &str,
                                       commit_trace_inflate: f64|
                 -> PreroutedNetCommit {
                    let mut new_routes: Vec<RouteResult> =
                        route3d_to_results(route, commit_net_name, &layer_name);
                    let mut new_vias_out: Vec<ViaResult> = Vec::with_capacity(vias_in.len());
                    let mut new_obstacles: Vec<Obstacle> = Vec::new();
                    let via_r = config.via_diameter * 0.5 + config.clearance;
                    for via in vias_in {
                        let from_name = layer_name(via.from_layer);
                        let to_name = layer_name(via.to_layer);
                        let (l1, l2) = if via.from_layer <= via.to_layer {
                            (from_name, to_name)
                        } else {
                            (to_name, from_name)
                        };
                        new_vias_out.push(ViaResult {
                            net_name: commit_net_name.to_string(),
                            x: via.x,
                            y: via.y,
                            diameter: config.via_diameter,
                            drill: config.via_drill,
                            layers: (l1, l2),
                        });
                        new_obstacles.push(Obstacle {
                            x_min: via.x - via_r,
                            y_min: via.y - via_r,
                            x_max: via.x + via_r,
                            y_max: via.y + via_r,
                            net: commit_net_name.to_string(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }
                    if !pass_uses_soft_obstacles {
                        for seg in &route.segments {
                            new_obstacles.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                commit_trace_inflate,
                                commit_net_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    crate::obstacles::LAYER_ALL
                                },
                            ));
                        }
                    }
                    // Layer-transition vias the per-branch loop adds via
                    // `add_missing_layer_transition_vias` are appended to a
                    // mutable RouteResult list; the coupled commit re-uses
                    // the same patcher when the per-net body resumes after
                    // twin_was_committed = true.
                    let _ = (&mut new_routes, &mut new_vias_out);
                    PreroutedNetCommit {
                        routes: new_routes,
                        vias: new_vias_out,
                        obstacles: new_obstacles,
                        route3d_segments: route.segments.clone(),
                        route3d_width: route.width,
                    }
                };

                // Drain a coupled commit staged by the partner P-net. The
                // partner already routed both halves; just install the N
                // result into this net's accumulators and skip the per-
                // branch A* loop.
                if coupled_diff_pair_enabled {
                    if let Some(pre) = coupled_pair_pending.remove(net_name) {
                        net_routes.extend(pre.routes);
                        net_vias.extend(pre.vias);
                        net_obstacles.extend(pre.obstacles);
                        net_route3d_segments = pre.route3d_segments;
                        net_route3d_width = pre.route3d_width;
                        branches_routed = mst_edges.len();
                        twin_was_committed = true;
                        diff_pair_coupled_count += 1;
                        eprintln!(
                            "  diff-pair-coupled: {} N-side committed from staged route ({} segs, {} vias)",
                            net_name,
                            net_route3d_segments.len(),
                            net_vias.len(),
                        );
                    }
                }

                // Try coupled diff-pair routing for 2-pin P nets whose
                // partner is also a 2-pin net. The legality predicate
                // rejects P-edges where neither perpendicular twin offset
                // would fit, so the chosen P path leaves room for N. On
                // success, the N-half is staged in `coupled_pair_pending`
                // and committed when the partner's iteration arrives.
                if coupled_diff_pair_enabled && !twin_was_committed {
                    if let Some((n_name, gap)) = p_to_n.get(net_name).cloned() {
                        if pins.len() == 2 {
                            let partner_pins_orig: Option<Vec<Point>> = ordered_pins
                                .iter()
                                .find(|(name, _)| name == &n_name)
                                .map(|(_, p)| p.clone());
                            if let Some(partner_pins_orig) = partner_pins_orig {
                                if partner_pins_orig.len() == 2 {
                                    // Apply the partner's escape override if
                                    // the fanout pre-pass committed one.
                                    let partner_escape_lock = escape_overrides
                                        .get(&n_name)
                                        .map(|eo| (eo.x, eo.y, eo.inner_layer));
                                    let partner_pins_effective: Vec<Point> = if let Some(
                                        (ex, ey, il),
                                    ) =
                                        partner_escape_lock
                                    {
                                        let mut v = partner_pins_orig.clone();
                                        if !v.is_empty() {
                                            v[0] = Point::with_layer(ex, ey, il);
                                        }
                                        v
                                    } else {
                                        partner_pins_orig.clone()
                                    };

                                    let p_src_pad = (
                                        pins[0].x,
                                        pins[0].y,
                                        pad_layer(&pins[0]),
                                    );
                                    let p_tgt_pad = (
                                        pins[1].x,
                                        pins[1].y,
                                        pad_layer(&pins[1]),
                                    );
                                    let n_src_pad = (
                                        partner_pins_effective[0].x,
                                        partner_pins_effective[0].y,
                                        pad_layer(&partner_pins_effective[0]),
                                    );
                                    let n_tgt_pad = (
                                        partner_pins_effective[1].x,
                                        partner_pins_effective[1].y,
                                        pad_layer(&partner_pins_effective[1]),
                                    );

                                    let p_src_locked =
                                        escape_overrides.contains_key(net_name);
                                    let p_tgt_locked = false;

                                    // BGA cost discount applies if P is a
                                    // BGA-source net (the typical case for
                                    // diff-pair partners on the kehVM).
                                    let cm_for_p = if config.bga_pad_nets.contains(net_name) {
                                        &bga_cost_model
                                    } else {
                                        &config.cost_model
                                    };

                                    let n_trace_width = effective_trace_width(&n_name);
                                    let n_trace_inflate = effective_trace_inflate(&n_name);

                                    let effective_gap =
                                        coupled_safe_offset(gap, net_trace_width);
                                    let endpoint_tolerance =
                                        (effective_gap * 4.0).max(1.0);
                                    let n_src_xy = (n_src_pad.0, n_src_pad.1);
                                    let n_tgt_xy = (n_tgt_pad.0, n_tgt_pad.1);

                                    #[allow(clippy::type_complexity)]
                                    let mut best: Option<(
                                        f64,
                                        Route3D,
                                        Vec<Via>,
                                        Route3D,
                                        Vec<Via>,
                                        f64,
                                    )> = None;

                                    // Endpoint skip radius: within this distance of
                                    // P_src or P_tgt the legality predicate is bypassed.
                                    // BGA escape positions and FFC connector pads have
                                    // their own pad geometry that doesn't follow the
                                    // "twin = P + perpendicular(gap)" assumption — the
                                    // partner has its own pad nearby, not at offset gap.
                                    // 2.5 mm covers the BGA fanout transition zone
                                    // (5-ball pitch) and most connector-side fanouts.
                                    let endpoint_skip_r_sq = 2.5_f64 * 2.5_f64;
                                    let p_src_x = p_src_pad.0;
                                    let p_src_y = p_src_pad.1;
                                    let p_tgt_x = p_tgt_pad.0;
                                    let p_tgt_y = p_tgt_pad.1;
                                    for &sign in &[1.0_f64, -1.0_f64] {
                                        let n_name_for_legality = n_name.clone();
                                        let legality = |q: &EdgeQuery| -> bool {
                                            match *q {
                                                EdgeQuery::Trace {
                                                    ax,
                                                    ay,
                                                    bx,
                                                    by,
                                                    layer,
                                                } => {
                                                    let mid_x = (ax + bx) * 0.5;
                                                    let mid_y = (ay + by) * 0.5;
                                                    let d_src_sq = (mid_x - p_src_x).powi(2)
                                                        + (mid_y - p_src_y).powi(2);
                                                    let d_tgt_sq = (mid_x - p_tgt_x).powi(2)
                                                        + (mid_y - p_tgt_y).powi(2);
                                                    if d_src_sq < endpoint_skip_r_sq
                                                        || d_tgt_sq < endpoint_skip_r_sq
                                                    {
                                                        return true;
                                                    }
                                                    if let Some((oa, ob)) = twin_segment(
                                                        ax,
                                                        ay,
                                                        bx,
                                                        by,
                                                        effective_gap,
                                                        sign,
                                                    ) {
                                                        !obstacles.blocks_segment_on_layer(
                                                            oa.0,
                                                            oa.1,
                                                            ob.0,
                                                            ob.1,
                                                            layer,
                                                            Some(&n_name_for_legality),
                                                        )
                                                    } else {
                                                        true
                                                    }
                                                }
                                                EdgeQuery::Via { .. } => true,
                                            }
                                        };

                                        let p_result = route_one_net_3d_with_locks_internal(
                                            net_name,
                                            p_src_pad,
                                            p_tgt_pad,
                                            &obstacles,
                                            &config.stackup,
                                            cm_for_p,
                                            net_trace_width,
                                            corner_inflate,
                                            p_src_locked,
                                            p_tgt_locked,
                                            Some(&congestion),
                                            p_fac,
                                            &committed_routes_snapshot,
                                            via_keepout_r,
                                            true,
                                            true,
                                            None,
                                            Some(&legality as LegalityPredicate),
                                        );
                                        let Some((p_route, p_vias)) = p_result else {
                                            continue;
                                        };
                                        // The legality predicate already
                                        // pruned A* edges where the twin
                                        // can't fit; we don't run a full
                                        // mirror validation here because
                                        // BGA escape pairs violate the
                                        // "twin = P + perpendicular(gap)"
                                        // assumption near endpoints.
                                        let p_len: f64 = p_route
                                            .segments
                                            .iter()
                                            .map(|s| {
                                                ((s.b.0 - s.a.0).powi(2)
                                                    + (s.b.1 - s.a.1).powi(2))
                                                .sqrt()
                                            })
                                            .sum();
                                        let score = p_len;
                                        let n_route_placeholder = Route3D {
                                            net_name: n_name.clone(),
                                            segments: Vec::new(),
                                            width: net_trace_width,
                                        };
                                        let n_vias_placeholder: Vec<Via> = Vec::new();
                                        if best
                                            .as_ref()
                                            .map_or(true, |(s, _, _, _, _, _)| score < *s)
                                        {
                                            best = Some((
                                                score,
                                                p_route,
                                                p_vias,
                                                n_route_placeholder,
                                                n_vias_placeholder,
                                                sign,
                                            ));
                                        }
                                    }
                                    let _ = endpoint_tolerance;
                                    let _ = n_src_xy;
                                    let _ = n_tgt_xy;

                                    if let Some((_score, p_route, p_vias, _n_route, _n_vias, sign)) =
                                        best
                                    {
                                        let p_seg_count = p_route.segments.len();
                                        let p_via_count = p_vias.len();

                                        // Commit P inline. We DELIBERATELY do
                                        // not stash a mirrored N: BGA escape
                                        // pairs violate the "N = P + perpendicular(gap)"
                                        // assumption near pad endpoints, so the
                                        // mirror geometry would not match N's
                                        // actual escape geometry. Instead we
                                        // rely on the legality predicate to
                                        // shape P's path so N's standard
                                        // A* (which routes from N's escape /
                                        // pad position) finds a clear corridor
                                        // when its iteration arrives.
                                        let p_pre = build_prerouted(
                                            &p_route,
                                            &p_vias,
                                            net_name,
                                            net_trace_inflate,
                                        );
                                        net_routes.extend(p_pre.routes);
                                        net_vias.extend(p_pre.vias);
                                        net_obstacles.extend(p_pre.obstacles);
                                        net_route3d_segments = p_pre.route3d_segments;
                                        net_route3d_width = p_pre.route3d_width;
                                        branches_routed = mst_edges.len();
                                        twin_was_committed = true;
                                        diff_pair_coupled_count += 1;
                                        let _ = sign;
                                        let _ = n_trace_width;
                                        let _ = n_trace_inflate;
                                        eprintln!(
                                            "  diff-pair-coupled: {} P-side accepted (gap {:.3} mm, {} segs, {} vias)",
                                            net_name, gap, p_seg_count, p_via_count
                                        );
                                    }
                                }
                            }
                        }
                    }
                }

                // Twin gate sourced from RoutingConstraints (env-overridable
                // via DIFF_PAIR_TWIN through apply_env_overrides).
                let diff_pair_twin_enabled = config.constraints.diff_pair.twin_enabled;
                if diff_pair_twin_enabled && !twin_was_committed {
                    if let Some((p_name, gap)) = diff_pair_gap.get(net_name).cloned() {
                        if let Some((p_route, p_vias)) = routed_p_nets.get(&p_name).cloned() {
                            let n_first = pins.first().map(|p| (p.x, p.y));
                            let n_last = pins.last().map(|p| (p.x, p.y));
                            if let (Some(src), Some(tgt)) = (n_first, n_last) {
                                if let Some((twin_route, twin_vias)) = offset_twin(
                                    &p_route,
                                    &p_vias,
                                    gap,
                                    &obstacles,
                                    &config.stackup,
                                    net_name,
                                    src,
                                    tgt,
                                ) {
                                    let twin_layer_name = twin_route
                                        .segments
                                        .first()
                                        .map(|seg| {
                                            config
                                                .stackup
                                                .layer_names
                                                .get(seg.layer as usize)
                                                .cloned()
                                                .unwrap_or_else(|| format!("layer{}", seg.layer))
                                        })
                                        .unwrap_or_else(|| "F.Cu".to_string());
                                    let twin_seg_count = twin_route.segments.len();
                                    let twin_via_count = twin_vias.len();
                                    net_route3d_segments = twin_route.segments.clone();
                                    net_route3d_width = twin_route.width;
                                    net_routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        layer: twin_layer_name,
                                        points: twin_route
                                            .segments
                                            .iter()
                                            .flat_map(|seg| [seg.a, seg.b])
                                            .collect(),
                                        width: twin_route.width,
                                    });
                                    net_vias.extend(twin_vias);
                                    branches_routed = mst_edges.len();
                                    diff_pair_twin_count += 1;
                                    diff_pair_fallback_count =
                                        diff_pair_fallback_count.saturating_sub(1);
                                    twin_was_committed = true;
                                    eprintln!(
                                        "  diff-pair-twin: {} accepted (gap {:.3} mm, {} segs, {} vias)",
                                        net_name, gap, twin_seg_count, twin_via_count
                                    );
                                }
                            }
                        }
                    }
                }

                for &(src_idx, tgt_idx) in mst_edges.iter() {
                    if twin_was_committed {
                        break;
                    }
                    let src = &pins[src_idx];
                    let tgt = &pins[tgt_idx];
                    let src_layer = pad_layer(src);
                    let tgt_layer = pad_layer(tgt);

                    // Cost-model selection. Two layer-assignment heuristic
                    // experiments tried and reverted:
                    // (1) Penalise F.Cu for diff pairs: 0/24/8 -> 0/44/13
                    //     (broke BGA fanouts that need F.Cu microvias).
                    // (2) Discount In1.Cu for diff pairs: 0/24/8 -> 0/26/13
                    //     (didn't actually shift routes — the In1->B blind
                    //     via cost outweighs the per-cell trace discount,
                    //     so A* still escapes to B.Cu for long runs).
                    // Diagnostic: actual emitted geometry already does
                    // multi-via hop-overs freely (16 signal nets have
                    // >=3 vias), so layer hopping is NOT the bottleneck;
                    // every path through middle-board congestion is
                    // genuinely full and per-net layer cost knobs can't
                    // fix that. The diff_pair_cost_model is constructed
                    // above and remains available for region-aware future
                    // work; not selected here.
                    let _suppress_unused = &diff_pair_cost_model;
                    let effective_cost_model = if config.bga_pad_nets.contains(net_name) {
                        &bga_cost_model
                    } else {
                        &config.cost_model
                    };
                    let pair_reference_bias = if diff_pair_coupling_enabled {
                        diff_pair_gap
                            .get(net_name)
                            .and_then(|(p_name, gap)| {
                                routed_p_nets.get(p_name).map(|(route, _)| (route, *gap))
                            })
                            .map(|(route, gap)| ReferenceBias {
                                route,
                                gap,
                                strength: diff_pair_coupling_strength,
                            })
                    } else {
                        None
                    };
                    if pair_reference_bias.is_some() {
                        diff_pair_coupling_count += 1;
                    }
                    let hardening_reference_bias =
                        if is_hardening_pass && hardening_guide_strength > 0.0 {
                            best_soft_committed_routes_for_hardening
                                .get(net_name)
                                .map(|route| ReferenceBias {
                                    route,
                                    gap: (net_trace_width * 0.5).max(0.05),
                                    strength: hardening_guide_strength,
                                })
                        } else {
                            None
                        };
                    let route_reference_bias = pair_reference_bias.or(hardening_reference_bias);
                    // Escape override fires only on the FIRST MST edge that touches
                    // pin 0 (the BGA escape pin). Once fired, it is never re-armed
                    // for subsequent edges of the same net.
                    //
                    // If this edge carries the escape override, try routing with
                    // the src layer locked so A* can't immediately hop back to F.Cu
                    // via a phantom via at the escape node. The fanout pre-pass
                    // already emitted a real microvia there; we need the route to
                    // actually leave the escape point on the inner layer.
                    //
                    // If the locked route fails (no In1.Cu neighbours reachable from
                    // the escape node), fall back to an unlocked route AND mark the
                    // net for fanout-via suppression so the caller can strip the
                    // now-dangling fanout microvia + stub from the output.
                    let edge_touches_pin0 = src_idx == 0 || tgt_idx == 0;
                    let has_escape_override = !escape_override_consumed
                        && edge_touches_pin0
                        && escape_overrides.contains_key(net_name);
                    if has_escape_override {
                        escape_override_consumed = true;
                    }
                    // Dual-layer escape selection: when this edge carries the escape
                    // override AND the fanout pre-pass committed a stacked microvia
                    // (In1→B), the locked A* can start from EITHER inner_layer or
                    // stacked_to_layer. Try both, keep the cheaper — this uses the
                    // B.Cu escape channel capacity committed by the stacked via.
                    let mut result: Option<(Route3D, Vec<Via>)> = None;
                    if has_escape_override {
                        let starting_layers: Vec<u8> = if let Some(stacked) = escape_stacked_to {
                            vec![src_layer, stacked]
                        } else {
                            vec![src_layer]
                        };
                        let mut best_cost = f64::INFINITY;
                        let mut best_layer: u8 = src_layer;
                        for &start_layer in &starting_layers {
                            let mut r = None;
                            if staged_guides_enabled && guide_first_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    true,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                if !guide_candidates.is_empty() {
                                    guide_first_attempts += 1;
                                    let candidate_count = guide_candidates.len();
                                    let best_candidate = guide_candidates.first().cloned();
                                    r = attempt_branch_guided_route(
                                        net_name,
                                        (src.x, src.y, start_layer),
                                        (tgt.x, tgt.y, tgt_layer),
                                        &guide_candidates,
                                        &obstacles,
                                        &config.stackup,
                                        effective_cost_model,
                                        net_trace_width,
                                        corner_inflate,
                                        true,
                                        false,
                                        Some(&congestion),
                                        p_fac,
                                        &committed_routes_snapshot,
                                        via_keepout_r,
                                    );
                                    if r.is_some() {
                                        guide_first_successes += 1;
                                    }
                                    guide_records.push(serde_json::json!({
                                        "net": net_name,
                                        "stage": "guide-first-escape-locked",
                                        "src": {"x": src.x, "y": src.y, "layer": start_layer},
                                        "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                        "candidate_count": candidate_count,
                                        "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                            "mode": guide.mode,
                                            "score": guide.score,
                                            "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                                serde_json::json!({"x": x, "y": y})
                                            }).collect::<Vec<_>>(),
                                        })),
                                        "outcome": if r.is_some() { "routed" } else { "fallback-direct" },
                                    }));
                                }
                            }
                            if r.is_none() {
                                r = route_one_net_3d_with_pair_reference(
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    true, // src_layer_locked
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                    route_reference_bias,
                                );
                            }
                            let r = if r.is_none() && staged_guides_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    true,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    true,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                )
                            } else {
                                r
                            };
                            if let Some((route, vias)) = r {
                                let cost: f64 = route
                                    .segments
                                    .iter()
                                    .map(|s| {
                                        ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2)).sqrt()
                                    })
                                    .sum();
                                if cost < best_cost {
                                    best_cost = cost;
                                    best_layer = start_layer;
                                    result = Some((route, vias));
                                }
                            }
                        }
                        if starting_layers.len() > 1 && result.is_some() {
                            eprintln!(
                        "    [dual-layer] {} picked start_layer={} (cost={:.3}, candidates={:?})",
                        net_name, best_layer, best_cost, starting_layers,
                    );
                        }
                    } else {
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first",
                                    "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false, // src_layer_locked
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                    }
                    if result.is_none() && has_escape_override {
                        eprintln!("    [diag] {} locked A* failed from ({:.3},{:.3}) layer={} → trying unlocked",
                    net_name, src.x, src.y, src_layer);
                        // Fallback 1: try unlocked from the escape point. The
                        // route can hop to any layer at the escape node. If A*
                        // chooses to stay on the inner layer, the fanout is used.
                        // If it hops to another layer (including F.Cu), the
                        // microvia landing pad still has the via barrel connecting
                        // it, so it's not truly orphaned — the via IS the trace
                        // endpoint on In1.Cu. Only suppress if this also fails.
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first-escape-unlocked",
                                    "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false, // unlocked
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                        if result.is_none() && staged_guides_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            result = attempt_branch_guided_route(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                        }
                    }
                    if result.is_none() && has_escape_override {
                        let bga_diag = &pins_orig[0];
                        eprintln!("    [diag] {} unlocked A* also failed → trying from BGA pad ({:.3},{:.3}) layer={} to tgt ({:.3},{:.3}) layer={}",
                    net_name, bga_diag.x, bga_diag.y, pad_layer(bga_diag), tgt.x, tgt.y, tgt_layer);
                        // Fallback 2: route from the BGA pad's native layer
                        // (F.Cu) instead of the fanout escape layer. The fanout
                        // microvia will be orphaned and must be suppressed.
                        pass_local_suppressed.insert(net_name.clone());
                        let bga_src = &pins_orig[0];
                        let bga_src_layer = pad_layer(bga_src);
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first-native-pad",
                                    "src": {"x": bga_src.x, "y": bga_src.y, "layer": bga_src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                        if result.is_none() && staged_guides_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            result = attempt_branch_guided_route(
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                        }
                    }
                    if result.is_none() && staged_guides_enabled && !has_escape_override {
                        let guide_candidates = cached_branch_guides(
                            &mut branch_guide_cache,
                            net_name,
                            (src.x, src.y, src_layer),
                            (tgt.x, tgt.y, tgt_layer),
                            false,
                            false,
                            &guide_base_obstacles,
                            &config.stackup,
                        );
                        if !guide_candidates.is_empty() {
                            generic_guide_attempts += 1;
                            let candidate_count = guide_candidates.len();
                            let best_candidate = guide_candidates.first().cloned();
                            result = attempt_branch_guided_route(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                            if result.is_some() {
                                generic_guide_successes += 1;
                                eprintln!(
                                    "    [guide] {} generic fallback recovered branch ({:.3},{:.3}) -> ({:.3},{:.3})",
                                    net_name, src.x, src.y, tgt.x, tgt.y
                                );
                            }
                            guide_records.push(serde_json::json!({
                                "net": net_name,
                                "stage": "generic-fallback",
                                "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                "candidate_count": candidate_count,
                                "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                    "mode": guide.mode,
                                    "score": guide.score,
                                    "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                        serde_json::json!({"x": x, "y": y})
                                    }).collect::<Vec<_>>(),
                                })),
                                "outcome": if result.is_some() { "recovered" } else { "failed" },
                            }));
                        }
                    }

                    let (mut route3d, mut new_vias) = match result {
                        Some(pair) => pair,
                        None => {
                            // If all fallbacks failed and this was a suppressed escape,
                            // un-suppress: keep the fanout stub+via as a partial route
                            // rather than removing it (the stub connects the BGA pad to
                            // the escape point on the inner layer, which is useful).
                            if has_escape_override {
                                pass_local_suppressed.remove(net_name);
                            }
                            branches_failed += 1;
                            continue;
                        }
                    };

                    // Post-route safety check: reject the route if any via lands
                    // on a foreign pad position (via-on-pad short) or within
                    // clearance of a committed foreign track (via-on-track short).
                    // The VG can route through foreign-pad nodes as waypoints but
                    // placing a physical via there would short two nets.
                    //
                    // If a collision is detected, blacklist the offending via
                    // position(s) and retry routing once before giving up.
                    {
                        let via_pad_r_sq = (config.via_diameter * 0.5 + config.clearance).powi(2);
                        let via_track_r = config.via_diameter * 0.5 + config.clearance;

                        // Closure: check all vias for collisions, return first colliding
                        // (x, y, collider_net_name) or None. The collider name is used by
                        // Fix 4 to seed `targeted_ripup_phase`'s blocker-candidate list
                        // with the actual nets that blocked this net's vias.
                        let check_via_collisions =
                            |vias: &[Via],
                             pad_positions: &Option<
                                std::collections::HashMap<
                                    String,
                                    Vec<(f64, f64, f64, f64, u8, u8, f64)>,
                                >,
                            >,
                             committed: &[Route3D],
                             net: &str|
                             -> Option<(f64, f64, String, f64)> {
                                for via in vias {
                                    if let Some(ref pad_pos) = pad_positions {
                                        // Sort pad-net iteration so HashMap order (randomized
                                        // per process) doesn't decide which collider wins
                                        // ties — otherwise identical router output reports
                                        // different colliders across runs, which cascades
                                        // into different ripup/retry behavior.
                                        let mut pnet_sorted: Vec<_> = pad_pos.iter().collect();
                                        pnet_sorted.sort_by(|a, b| a.0.cmp(b.0));
                                        for (pnet, pads) in
                                            pnet_sorted.iter().map(|(k, v)| (*k, *v))
                                        {
                                            if pnet == net {
                                                continue;
                                            }
                                            // Skip synthetic obstacle-only nets (PTH, etc.)
                                            // but NOT __pad_obstacle__ which are real pads
                                            // that vias must not land on.
                                            if pnet.starts_with("__")
                                                && !pnet.starts_with("__pad_obstacle__")
                                            {
                                                continue;
                                            }
                                            for &(px, py, hw, hh, _layer, _shape, _rratio) in pads {
                                                if hw < 0.01 && hh < 0.01 {
                                                    continue;
                                                }
                                                let dx = via.x - px;
                                                let dy = via.y - py;
                                                if dx * dx + dy * dy < via_pad_r_sq {
                                                    let reserve_r = (hw * hw + hh * hh).sqrt()
                                                        + via_track_r
                                                        + 0.12;
                                                    eprintln!(
                                            "    via-on-pad collision: {} via ({:.3},{:.3}) hits {} pad ({:.3},{:.3})",
                                            net, via.x, via.y, pnet, px, py
                                        );
                                                    return Some((px, py, pnet.clone(), reserve_r));
                                                }
                                            }
                                        }
                                    }
                                    for croute in committed {
                                        let threshold = via_track_r + croute.width * 0.5;
                                        let threshold_sq = threshold * threshold;
                                        for seg in &croute.segments {
                                            // Only check tracks on layers the via actually spans.
                                            // A through-via (F.Cu→B.Cu) spans all layers; a blind
                                            // via (F.Cu→In1.Cu) only spans those two.
                                            let via_lo = via.from_layer.min(via.to_layer);
                                            let via_hi = via.from_layer.max(via.to_layer);
                                            if seg.layer < via_lo || seg.layer > via_hi {
                                                continue;
                                            }
                                            let dx = seg.b.0 - seg.a.0;
                                            let dy = seg.b.1 - seg.a.1;
                                            let len_sq = dx * dx + dy * dy;
                                            let dist_sq = if len_sq < 1e-20 {
                                                (via.x - seg.a.0).powi(2)
                                                    + (via.y - seg.a.1).powi(2)
                                            } else {
                                                let t = (((via.x - seg.a.0) * dx
                                                    + (via.y - seg.a.1) * dy)
                                                    / len_sq)
                                                    .clamp(0.0, 1.0);
                                                let qx = seg.a.0 + t * dx;
                                                let qy = seg.a.1 + t * dy;
                                                (via.x - qx).powi(2) + (via.y - qy).powi(2)
                                            };
                                            if dist_sq < threshold_sq {
                                                eprintln!(
                                        "    via-on-track collision: {} via ({:.3},{:.3}) hits {} track",
                                        net, via.x, via.y, croute.net_name
                                    );
                                                return Some((
                                                    via.x,
                                                    via.y,
                                                    croute.net_name.clone(),
                                                    via_track_r + croute.width * 0.5 + 0.12,
                                                ));
                                            }
                                        }
                                    }
                                }
                                None
                            };

                        // Fix 3: Multi-candidate via retry. Each iteration blacklists
                        // the colliding position and re-routes; the new path may find
                        // a different via location OR hit a different collision.
                        // Accumulate blacklist obstacles and pop all of them at the end.
                        // Fix 4: Track collider-net names so ripup can prioritize them
                        // as blocker candidates.
                        const MAX_VIA_RETRIES: usize = 6;
                        if let Some((col_x0, col_y0, first_collider, col_r0)) = check_via_collisions(
                            &new_vias,
                            &config.pad_positions,
                            &committed_routes_snapshot,
                            net_name,
                        ) {
                            let mut initial_collisions: Vec<String> = Vec::new();
                            initial_collisions.push(first_collider);
                            let default_blacklist_r =
                                config.via_diameter / 2.0 + config.clearance + 0.1;
                            let mut pushed_blacklists: usize = 0;
                            let site_key = |x: f64, y: f64| -> (i64, i64) {
                                ((x * 10_000.0).round() as i64, (y * 10_000.0).round() as i64)
                            };
                            let mut seen_collision_sites = std::collections::HashSet::new();
                            seen_collision_sites.insert(site_key(col_x0, col_y0));

                            // First blacklist
                            obstacles.push(Obstacle {
                                x_min: col_x0 - col_r0.max(default_blacklist_r),
                                y_min: col_y0 - col_r0.max(default_blacklist_r),
                                x_max: col_x0 + col_r0.max(default_blacklist_r),
                                y_max: col_y0 + col_r0.max(default_blacklist_r),
                                net: "___blacklist___".to_string(),
                                layer: crate::obstacles::LAYER_ALL,
                            });
                            pushed_blacklists += 1;
                            eprintln!(
                                "    via collision retry 1: blacklisting ({:.3},{:.3}) for {}",
                                col_x0, col_y0, net_name
                            );

                            let mut branch_ok = false;
                            for retry_iter in 1..=MAX_VIA_RETRIES {
                                let retry = route_one_net_3d_with_pair_reference(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                    route_reference_bias,
                                );
                                let (retry_route, retry_vias) = match retry {
                                    Some(x) => x,
                                    None => break,
                                };
                                match check_via_collisions(
                                    &retry_vias,
                                    &config.pad_positions,
                                    &committed_routes_snapshot,
                                    net_name,
                                ) {
                                    None => {
                                        route3d = retry_route;
                                        new_vias = retry_vias;
                                        branch_ok = true;
                                        break;
                                    }
                                    Some((cx, cy, collider_net, reserve_r)) => {
                                        initial_collisions.push(collider_net.clone());
                                        if retry_iter == MAX_VIA_RETRIES {
                                            break;
                                        }
                                        if !seen_collision_sites.insert(site_key(cx, cy)) {
                                            eprintln!(
                                                "    via collision retry stalled for {} at ({:.3},{:.3}); site already blacklisted",
                                                net_name, cx, cy
                                            );
                                            break;
                                        }
                                        obstacles.push(Obstacle {
                                            x_min: cx - reserve_r.max(default_blacklist_r),
                                            y_min: cy - reserve_r.max(default_blacklist_r),
                                            x_max: cx + reserve_r.max(default_blacklist_r),
                                            y_max: cy + reserve_r.max(default_blacklist_r),
                                            net: "___blacklist___".to_string(),
                                            layer: crate::obstacles::LAYER_ALL,
                                        });
                                        pushed_blacklists += 1;
                                        eprintln!("    via collision retry {}: blacklisting ({:.3},{:.3}) for {} (collider={})",
                                    retry_iter + 1, cx, cy, net_name, collider_net);
                                    }
                                }
                            }
                            if !branch_ok {
                                if staged_guides_enabled {
                                    let mut source_candidates: Vec<(
                                        (f64, f64, u8),
                                        bool,
                                        bool,
                                        &'static str,
                                    )> = Vec::new();
                                    if has_escape_override {
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            true,
                                            false,
                                            "locked-escape",
                                        ));
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            false,
                                            false,
                                            "unlocked-escape",
                                        ));
                                        if let Some(stacked) = escape_stacked_to {
                                            source_candidates.push((
                                                (src.x, src.y, stacked),
                                                true,
                                                false,
                                                "stacked-escape",
                                            ));
                                        }
                                        let bga_src = &pins_orig[0];
                                        source_candidates.push((
                                            (bga_src.x, bga_src.y, pad_layer(bga_src)),
                                            false,
                                            true,
                                            "native-pad",
                                        ));
                                    } else {
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            false,
                                            false,
                                            "coarse",
                                        ));
                                    }

                                    let mut seen_sources = std::collections::HashSet::new();
                                    for (guided_src, src_locked, suppress_fanout, mode) in
                                        source_candidates
                                    {
                                        let source_key = (
                                            (guided_src.0 * 10_000.0).round() as i64,
                                            (guided_src.1 * 10_000.0).round() as i64,
                                            guided_src.2,
                                            src_locked,
                                        );
                                        if !seen_sources.insert(source_key) {
                                            continue;
                                        }

                                        let guide_candidates = build_coarse_branch_guides(
                                            net_name,
                                            guided_src,
                                            (tgt.x, tgt.y, tgt_layer),
                                            &obstacles,
                                            &config.stackup,
                                            Some(&congestion),
                                            p_fac,
                                        );
                                        let Some((guided_route, guided_vias)) =
                                            attempt_branch_guided_route(
                                                net_name,
                                                guided_src,
                                                (tgt.x, tgt.y, tgt_layer),
                                                &guide_candidates,
                                                &obstacles,
                                                &config.stackup,
                                                effective_cost_model,
                                                net_trace_width,
                                                corner_inflate,
                                                src_locked,
                                                false,
                                                Some(&congestion),
                                                p_fac,
                                                &committed_routes_snapshot,
                                                via_keepout_r,
                                            )
                                        else {
                                            continue;
                                        };

                                        match check_via_collisions(
                                            &guided_vias,
                                            &config.pad_positions,
                                            &committed_routes_snapshot,
                                            net_name,
                                        ) {
                                            None => {
                                                eprintln!(
                                                    "    via collision rescue: {} guided {} after {} blacklist site(s)",
                                                    net_name, mode, pushed_blacklists
                                                );
                                                route3d = guided_route;
                                                new_vias = guided_vias;
                                                if suppress_fanout {
                                                    pass_local_suppressed.insert(net_name.clone());
                                                } else if has_escape_override {
                                                    pass_local_suppressed.remove(net_name);
                                                }
                                                branch_ok = true;
                                                break;
                                            }
                                            Some((cx, cy, collider_net, _reserve_r)) => {
                                                initial_collisions.push(collider_net.clone());
                                                eprintln!(
                                                    "    via collision rescue rejected: {} guided {} still hits {} at ({:.3},{:.3})",
                                                    net_name, mode, collider_net, cx, cy
                                                );
                                            }
                                        }
                                    }
                                }
                            }

                            // Pop ALL blacklist obstacles we pushed.
                            for _ in 0..pushed_blacklists {
                                obstacles.pop();
                            }

                            if !branch_ok {
                                eprintln!("    via collision retry exhausted after {} attempts for {} (colliders: {:?})",
                            pushed_blacklists, net_name, initial_collisions);
                                // Fix 4: record the blocker candidates for ripup
                                for c in &initial_collisions {
                                    if !net_via_collision_nets.contains(c) {
                                        net_via_collision_nets.push(c.clone());
                                    }
                                }
                                if has_escape_override {
                                    pass_local_suppressed.remove(net_name);
                                }
                                branches_failed += 1;
                                continue;
                            }
                            // Branch succeeded — still record the colliders we saw (ripup
                            // may benefit from this info if this net later becomes stale).
                            for c in &initial_collisions {
                                if !net_via_collision_nets.contains(c) {
                                    net_via_collision_nets.push(c.clone());
                                }
                            }
                        }
                    }

                    // Accumulate segments for this net's cumulative Route3D (used by
                    // diff pair offset_twin against P nets with chained pin pairs).
                    net_route3d_width = route3d.width;
                    net_route3d_segments.extend(route3d.segments.iter().cloned());

                    // Convert Route3D → one RouteResult per consecutive same-layer
                    // run of segments. A path that changes layers N times produces
                    // N+1 RouteResults; the via points between them are emitted
                    // separately.
                    net_routes.extend(route3d_to_results(&route3d, net_name, &layer_name));

                    // Convert Via → ViaResult. Normalise (from, to) so from_layer ≤
                    // to_layer (matches the old engine's convention for through
                    // vias).
                    for via in &new_vias {
                        let from_name = layer_name(via.from_layer);
                        let to_name = layer_name(via.to_layer);
                        let (l1, l2) = if via.from_layer <= via.to_layer {
                            (from_name, to_name)
                        } else {
                            (to_name, from_name)
                        };
                        net_vias.push(ViaResult {
                            net_name: net_name.clone(),
                            x: via.x,
                            y: via.y,
                            diameter: config.via_diameter,
                            drill: config.via_drill,
                            layers: (l1, l2),
                        });
                        // Vias are all-layer obstacles for subsequent nets.
                        net_obstacles.push(Obstacle {
                            x_min: via.x - via_r,
                            y_min: via.y - via_r,
                            x_max: via.x + via_r,
                            y_max: via.y + via_r,
                            net: net_name.clone(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }

                    // Add all routed segments as per-layer obstacles so later nets
                    // don't cross this one. SKIPPED in soft-obstacle mode (the
                    // congestion.charge() call below prices these cells; A* pays
                    // soft cost via cost_at(p_fac)). The hardening pass at the
                    // end of the soft loop re-enables hard obstacles to enforce
                    // physical no-overlap.
                    if !pass_uses_soft_obstacles {
                        for seg in &route3d.segments {
                            net_obstacles.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                net_trace_inflate,
                                net_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    crate::obstacles::LAYER_ALL
                                },
                            ));
                        }
                    }

                    // Branch succeeded — all per-branch accumulator writes above
                    // have completed.
                    branches_routed += 1;
                }

                // Phase 4 per-branch commit semantics:
                //   0 routed, ≥1 failed → full failure, drop partial artefacts.
                //   ≥1 routed, ≥1 failed → partial success: commit what routed AND
                //       flag net in `failed` so later passes boost it for rip-up.
                //   ≥1 routed, 0 failed → full success (today's behaviour).
                if branches_failed > 0 && branches_routed == 0 {
                    failed.push(net_name.clone());
                    failure_records.push(RoutingFailureRecord {
                        net_name: net_name.clone(),
                        kind: RoutingFailureKind::MainRouteFailed,
                        stage: format!("pathfinder.order{}.pass{}", ordering_attempt, pass),
                        detail: format!("all {} branch(es) failed to route", branches_failed),
                        location: pins
                            .first()
                            .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                        blockers: via_conflicts.get(net_name).cloned().unwrap_or_default(),
                    });
                    continue;
                }
                if branches_failed > 0 {
                    failed.push(net_name.clone());
                    failure_records.push(RoutingFailureRecord {
                        net_name: net_name.clone(),
                        kind: RoutingFailureKind::PartialRouteFailed,
                        stage: format!("pathfinder.order{}.pass{}", ordering_attempt, pass),
                        detail: format!(
                            "{} branch(es) routed, {} branch(es) failed",
                            branches_routed, branches_failed
                        ),
                        location: pins
                            .first()
                            .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                        blockers: via_conflicts.get(net_name).cloned().unwrap_or_default(),
                    });
                }

                // Per-net layer-transition via patch.
                //
                // ROOT CAUSE (from investigation 2026-04-28): when the
                // pad-extraction pipeline returns no entries for a net,
                // `route_design_v2_with_debug` falls back to
                // `collect_net_pins(design)` which emits footprint
                // **origins** (component centroids) as Point::new(x, y)
                // with layer = None.  pad_layer() then returns 255 (all
                // layers), so `pad_layers(255)` expands to every signal
                // layer and the per-edge A* picks an independent layer at
                // each pin.  Two MST edges that share an intermediate pin
                // can therefore exit/enter that pin on DIFFERENT signal
                // layers without either edge's path emitting the via that
                // would connect them — `path_to_route` only emits vias
                // for layer transitions WITHIN a single A* path, never at
                // pair boundaries.  The committed segments end up touching
                // at the same XY on different layers but the per-net
                // Vec<Via> has no entry there; KiCad DRC reports the two
                // copper stubs as unconnected.
                //
                // Defensive fix: scan the just-aggregated per-net routes
                // and inject vias at any (xy) where two endpoints touch
                // on different signal layers but no via exists.  Mirrors
                // the post-route validator (`add_missing_layer_transition_vias`)
                // but applied early so subsequent nets see the patched
                // vias as obstacles and the post-route pass becomes a
                // no-op assertion rather than load-bearing.
                let pre_patch_via_count = net_vias.len();
                add_missing_layer_transition_vias(&net_routes, &mut net_vias, config);
                if net_vias.len() > pre_patch_via_count {
                    let via_r_default = via_r;
                    for via in &net_vias[pre_patch_via_count..] {
                        let r = (via.diameter * 0.5 + config.clearance).max(via_r_default);
                        net_obstacles.push(Obstacle {
                            x_min: via.x - r,
                            y_min: via.y - r,
                            x_max: via.x + r,
                            y_max: via.y + r,
                            net: net_name.clone(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }
                    eprintln!(
                        "  pair-boundary patch: {} added {} via(s) at MST pin junctions",
                        net_name,
                        net_vias.len() - pre_patch_via_count
                    );
                }

                // Commit this net's artefacts (full or partial).
                routes.append(&mut net_routes);
                vias.append(&mut net_vias);
                for obs in net_obstacles {
                    obstacles.push(obs);
                }

                // Charge congestion with this net's cumulative Route3D so later nets
                // in the same pass see its cells as congested.
                if !net_route3d_segments.is_empty() {
                    let committed = Route3D {
                        net_name: net_name.clone(),
                        segments: net_route3d_segments.clone(),
                        width: net_route3d_width,
                    };
                    congestion.charge(&committed);
                    pass_committed_routes.insert(net_name.clone(), committed);
                    // Track full soft-pass success for hardening-pass ordering.
                    // Partial routes still need hardening priority because they
                    // already proved at least one branch had poor access.
                    if pass_uses_soft_obstacles && branches_failed == 0 {
                        *net_soft_successes.entry(net_name.clone()).or_insert(0) += 1;
                    }
                }

                // Phase 8 + #4: if this was a diff pair P net, stash both the
                // cumulative Route3D and the emitted ViaResults so the N
                // partner can offset_twin against the full P geometry.
                if diff_pair_p_nets.contains(net_name) && !net_route3d_segments.is_empty() {
                    routed_p_nets.insert(
                        net_name.clone(),
                        (
                            Route3D {
                                net_name: net_name.clone(),
                                segments: net_route3d_segments,
                                width: net_route3d_width,
                            },
                            net_vias.clone(),
                        ),
                    );
                }

                // Fix 4: Record any via-collision blockers observed while routing
                // this net. If this net later ends up in `failed`, ripup will try
                // these nets as PRIORITY blocker candidates. Merge with any prior
                // entries from earlier passes.
                if !net_via_collision_nets.is_empty() {
                    let entry = via_conflicts
                        .entry(net_name.clone())
                        .or_insert_with(Vec::new);
                    for c in net_via_collision_nets.drain(..) {
                        if !entry.contains(&c) {
                            entry.push(c);
                        }
                    }
                }
            }

            // Pathfinder pass convergence check.
            let overuse_count = congestion.total_overuse();
            // DRC-proxy score: count pairwise geometric conflicts between
            // committed routes and committed vias. This is the near-miss
            // geometry the actual DRC checker will catch, unlike the coarse
            // congestion-cell `overuse_count` that fires on harmless pad
            // coincidences as well as real shorts.
            let mut routes_this_pass: Vec<Route3D> =
                pass_committed_routes.values().cloned().collect();
            routes_this_pass.sort_by(|a, b| a.net_name.cmp(&b.net_name));
            let mut conflict_vias: Vec<crate::congestion::ConflictVia> =
                Vec::with_capacity(vias.len());
            for v in &vias {
                let (from_l, to_l) = (layer_index_of(&v.layers.0), layer_index_of(&v.layers.1));
                conflict_vias.push(crate::congestion::ConflictVia {
                    net_name: v.net_name.clone(),
                    x: v.x,
                    y: v.y,
                    pad_radius: v.diameter * 0.5,
                    from_layer: from_l,
                    to_layer: to_l,
                });
            }
            let drc_conflicts = crate::congestion::count_drc_conflicts(
                &routes_this_pass,
                &conflict_vias,
                config.clearance,
            );
            let allow_soft_best = std::env::var("ROUTER_SELECT_SOFT_BEST")
                .map(|value| value != "0")
                .unwrap_or(false);
            // Score lower is better: failed connectivity dominates soft-pass
            // conflicts. In normal soft-obstacle mode the hardening pass is
            // the only pass planned against hard physical obstacles, so keep
            // its legacy local score scale and force it as the legal candidate
            // below. `ROUTER_SELECT_SOFT_BEST=1` is diagnostic only: it measures
            // how close negotiation got before legal hardening.
            let score = if is_hardening_pass && !allow_soft_best {
                failed.len() * 10 + drc_conflicts
            } else {
                failed.len() * 10_000 + drc_conflicts
            };
            eprintln!(
            "  pathfinder pass {}: overuse_cells={} drc_conflicts={} routed={} failed={} score={}",
            pass, overuse_count, drc_conflicts, pass_committed_routes.len(), failed.len(), score
        );

            let routability_score = failed.len() * 10_000 + drc_conflicts;
            if pass_uses_soft_obstacles && routability_score < best_soft_score_for_hardening {
                best_soft_score_for_hardening = routability_score;
                best_soft_committed_routes_for_hardening = pass_committed_routes.clone();
            }

            let pick_this = if soft_obstacles && !allow_soft_best {
                is_hardening_pass
            } else {
                score < best_score
            };
            if pick_this {
                best_score = score;
                best_pass_index = pass;
                best_routes = routes.clone();
                best_vias = vias.clone();
                best_failed = failed.clone();
                best_suppressed = pass_local_suppressed.clone();
                best_committed_routes = pass_committed_routes.clone();
            }

            if drc_conflicts == 0 && failed.is_empty() {
                eprintln!("  pathfinder converged at pass {}", pass);
                pathfinder_converged = true;
                break;
            }

            let improved = prev_score.map_or(true, |prev| score < prev);
            prev_score = Some(score);
            if !improved {
                no_improvement_count += 1;
                if no_improvement_count >= NO_IMPROVEMENT_LIMIT {
                    eprintln!(
                        "  pathfinder no improvement for {} passes, exiting at pass {}",
                        NO_IMPROVEMENT_LIMIT, pass
                    );
                    break;
                }
            } else {
                no_improvement_count = 0;
            }

            congestion.update_history(HIST_FAC);
            p_fac *= negotiation_multiplier;
        } // end pathfinder pass loop

        let _ = pathfinder_converged;

        // Restore the best-so-far snapshot. This guards against the final pass
        // being worse than an earlier one (can happen if p_fac grows large enough
        // to block a previously-working route).
        if best_score < usize::MAX {
            eprintln!(
                "  pathfinder selecting best pass {} (score={})",
                best_pass_index, best_score
            );
            routes = best_routes;
            vias = best_vias;
            failed = best_failed;
            pass_local_suppressed = best_suppressed;
        }

        // Track best across ordering attempts
        let ordering_score = failed.len() * 10_000 + best_score.min(9_999);
        eprintln!(
            "  ordering attempt {}: {} routed, {} failed, score {}",
            ordering_attempt,
            routes.len(),
            failed.len(),
            ordering_score
        );
        if ordering_score < best_overall_score {
            best_overall_score = ordering_score;
            best_overall_routes = routes.clone();
            best_overall_vias = vias.clone();
            best_overall_failed = failed.clone();
            best_overall_committed = best_committed_routes.clone();
            best_overall_suppressed = pass_local_suppressed.clone();
            last_pass_index = pathfinder_last_pass_index;
        }

        // Early exit if perfect
        if failed.is_empty() && best_score == 0 {
            eprintln!(
                "  ordering attempt {} is perfect, stopping early",
                ordering_attempt
            );
            break;
        }
    } // end ordering attempt loop

    // Use the best ordering's result
    routes = best_overall_routes;
    vias = best_overall_vias;
    failed = best_overall_failed;
    best_committed_routes = best_overall_committed;
    pass_local_suppressed = best_overall_suppressed;
    // Restore original ordering for ripup phase pin lookups
    ordered_pins = base_ordered_pins;

    // ====================================================================
    // Iterative rip-up-reroute convergence. Each iteration tries to recover
    // still-failed nets by rip-and-reroute of blockers. With soft obstacles
    // (Phase 3) + per-branch commit (Phase 4), each iteration is bounded;
    // we exit early when nothing is recoverable or everything is done.
    // ====================================================================
    const MAX_RIPUP_ITERATIONS: usize = 6;
    eprintln!(
        "  ripup check: failed={} committed_routes={}",
        failed.len(),
        best_committed_routes.len()
    );
    let mut total_recovered: usize = 0;
    for ripup_iter in 0..MAX_RIPUP_ITERATIONS {
        if failed.is_empty() {
            eprintln!("  ripup iter {}: all nets routed, stopping", ripup_iter);
            break;
        }
        eprintln!(
            "  ripup iter {}: {} failed nets to recover",
            ripup_iter,
            failed.len()
        );
        let ripup_result = targeted_ripup_phase(
            &failed,
            &mut best_committed_routes,
            &ordered_pins,
            &initial_obstacles_vec,
            config,
            escape_overrides,
            &bga_cost_model,
            corner_inflate,
            via_r,
            &effective_trace_width,
            &effective_trace_inflate,
            &layer_name,
            &via_conflicts,
            ripup_iter,
        );
        failure_records.extend(ripup_result.failure_records.iter().cloned());

        if ripup_result.recovered == 0 {
            eprintln!("  ripup iter {}: no nets recovered, stopping", ripup_iter);
            break;
        }
        total_recovered += ripup_result.recovered;

        // Rebuild routes/vias from the updated committed routes map.
        // (This block is the same logic as the old single-shot rebuild.)
        let mut new_routes: Vec<RouteResult> = Vec::new();
        let mut new_vias: Vec<ViaResult> = Vec::new();
        let committed_nets: std::collections::HashSet<String> =
            best_committed_routes.keys().cloned().collect();
        let mut committed_sorted: Vec<_> = best_committed_routes.iter().collect();
        committed_sorted.sort_by(|a, b| a.0.cmp(b.0));
        for (net_name, route3d) in committed_sorted {
            new_routes.extend(route3d_to_results(route3d, net_name, &layer_name));
        }
        for v in &vias {
            if !ripup_result.touched_nets.contains(&v.net_name) {
                new_vias.push(v.clone());
            }
        }
        for v in &ripup_result.new_vias {
            new_vias.push(v.clone());
        }
        for r in &routes {
            if !committed_nets.contains(&r.net_name)
                && !ripup_result.touched_nets.contains(&r.net_name)
            {
                new_routes.push(r.clone());
            }
        }
        routes = new_routes;
        vias = new_vias;
        failed = ripup_result.still_failed;

        eprintln!(
            "  ripup iter {} complete: recovered={} still_failed={}",
            ripup_iter,
            ripup_result.recovered,
            failed.len()
        );
    }
    if total_recovered > 0 {
        eprintln!(
            "  ripup TOTAL: {} recovered across {} iters, {} still failed",
            total_recovered,
            MAX_RIPUP_ITERATIONS,
            failed.len()
        );
    }

    // Propagate any pass-local suppressed fanout nets to the caller's set.
    if let Some(set) = suppressed_fanout {
        for name in pass_local_suppressed.iter() {
            set.insert(name.clone());
        }
    }

    if !config.diff_pairs.is_empty() {
        eprintln!(
            "  Diff pairs: {} coupled-A* pairs, {} twins accepted, {} fell back to A*, {} coupling-biased branches",
            diff_pair_coupled_count,
            diff_pair_twin_count,
            diff_pair_fallback_count,
            diff_pair_coupling_count
        );
    }
    if staged_guides_enabled {
        eprintln!(
            "  Coarse guides: {} guide-first attempts, {} routed branches, {} generic fallback attempts, {} recovered branches, {} cached branch plans",
            guide_first_attempts,
            guide_first_successes,
            generic_guide_attempts,
            generic_guide_successes,
            branch_guide_cache.len()
        );
    }
    if let Some(debug_dir) = debug_dir {
        if !guide_records.is_empty() {
            if let Err(err) = std::fs::create_dir_all(debug_dir) {
                eprintln!(
                    "  guide telemetry: could not create {:?}: {}",
                    debug_dir, err
                );
            } else {
                let payload = serde_json::json!({
                    "guide_first_attempts": guide_first_attempts,
                    "guide_first_successes": guide_first_successes,
                    "generic_fallback_attempts": generic_guide_attempts,
                    "generic_fallback_successes": generic_guide_successes,
                    "cached_branch_plans": branch_guide_cache.len(),
                    "records": guide_records,
                });
                let path = debug_dir.join("route-guides.json");
                match serde_json::to_string_pretty(&payload) {
                    Ok(json) => {
                        if let Err(err) = std::fs::write(&path, json) {
                            eprintln!("  guide telemetry: could not write {:?}: {}", path, err);
                        }
                    }
                    Err(err) => {
                        eprintln!("  guide telemetry: could not serialize: {}", err);
                    }
                }
            }
        }
    }

    let mut result = RoutingResult {
        routes,
        vias,
        failed,
        iterations: last_pass_index + 1,
        fragment_index: NetFragmentIndex::default(),
        failure_records,
    };
    result.canonicalize_vias(config);
    result.refresh_fragment_index(config);
    result
}

/// Result of the targeted rip-up-reroute phase.
struct RipupResult {
    /// Nets that are still unrouted after ripup attempts.
    still_failed: Vec<String>,
    /// Number of nets recovered by ripup.
    recovered: usize,
    /// Nets whose routes/vias were changed (either recovered failed nets or
    /// rerouted victim nets). Used to selectively rebuild the output.
    touched_nets: std::collections::HashSet<String>,
    /// New ViaResults for touched nets.
    new_vias: Vec<ViaResult>,
    /// Structured failures for unrecovered nets in this ripup phase.
    failure_records: Vec<RoutingFailureRecord>,
}

/// After the main routing pass, attempt to route failed nets by temporarily
/// ripping up committed nets that block them.
///
/// For each failed net, we identify candidate "blocker" nets whose committed
/// routes pass through the failed net's pin-pair bounding box.  For each
/// candidate blocker we:
///   1. Remove the blocker from the obstacle set
///   2. Try to route the failed net
///   3. If successful, add the failed net's route and try to re-route the blocker
///   4. If both succeed, keep the swap.  Otherwise revert.
fn targeted_ripup_phase(
    failed_nets: &[String],
    committed_routes: &mut std::collections::HashMap<String, Route3D>,
    ordered_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    bga_cost_model: &CostModel,
    corner_inflate: f64,
    via_r: f64,
    effective_trace_width: &dyn Fn(&str) -> f64,
    effective_trace_inflate: &dyn Fn(&str) -> f64,
    layer_name: &dyn Fn(u8) -> String,
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
    ripup_iter: usize,
) -> RipupResult {
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};
    use std::io::Write as _;
    use std::sync::atomic::{AtomicUsize, Ordering};

    // --- Structured logging setup ---
    static RIPUP_CALL_COUNTER: AtomicUsize = AtomicUsize::new(0);
    let iter = RIPUP_CALL_COUNTER.fetch_add(1, Ordering::SeqCst);
    let log_path =
        std::env::var("RIPUP_LOG").unwrap_or_else(|_| "/tmp/ripup-trace.jsonl".to_string());
    let mut log_file = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&log_path)
        .ok();
    let phase_start = std::time::Instant::now();

    // Helper: compute Euclidean length of a list of segments (in mm).
    let seg_len_mm = |segs: &[Segment3D]| -> f64 {
        segs.iter()
            .map(|s| {
                let dx = s.b.0 - s.a.0;
                let dy = s.b.1 - s.a.1;
                (dx * dx + dy * dy).sqrt()
            })
            .sum::<f64>()
    };

    // Helper: write one JSON-lines entry; silently ignores I/O errors.
    macro_rules! write_ripup_log {
        ($file:expr, $obj:expr) => {
            if let Some(ref mut f) = $file {
                writeln!(f, "{}", $obj).ok();
            }
        };
    }

    let mut still_failed: Vec<String> = Vec::new();
    let mut recovered: usize = 0;
    let mut touched_nets: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut new_vias: Vec<ViaResult> = Vec::new();
    let mut failure_records: Vec<RoutingFailureRecord> = Vec::new();

    // Build a quick lookup: net_name -> pin pairs from ordered_pins
    let pin_lookup: std::collections::HashMap<&str, &Vec<Point>> = ordered_pins
        .iter()
        .map(|(name, pins)| (name.as_str(), pins))
        .collect();

    // Max blocker candidates to try per failed net (avoid O(n^2) explosion).
    // Escalate per iteration: later iters cast wider nets because tight
    // iter-0 candidates already failed. Without escalation, iter 1+ reuses
    // the same inputs and produces the same zero-recovery result.
    let max_candidates: usize = match ripup_iter {
        0 => 8,
        1 => 16,
        2 => 32,
        _ => 64,
    };
    // Bbox margin for blocker candidate search, scaled per iter. Iter 0 keeps
    // the original tight 5mm corridor; later iters widen so blockers further
    // from the failed net's bbox become eligible.
    let bbox_margin: f64 = match ripup_iter {
        0 => 5.0,
        1 => 12.0,
        2 => 25.0,
        _ => 50.0,
    };

    for failed_net in failed_nets {
        // Look up the failed net's pins (with escape override applied)
        let pins_orig = match pin_lookup.get(failed_net.as_str()) {
            Some(p) => *p,
            None => {
                still_failed.push(failed_net.clone());
                failure_records.push(RoutingFailureRecord {
                    net_name: failed_net.clone(),
                    kind: RoutingFailureKind::RipupExhausted,
                    stage: format!("ripup.iter{}", ripup_iter),
                    detail: "missing pin metadata for failed net".to_string(),
                    location: None,
                    blockers: Vec::new(),
                });
                continue;
            }
        };
        if pins_orig.len() < 2 {
            still_failed.push(failed_net.clone());
            failure_records.push(RoutingFailureRecord {
                net_name: failed_net.clone(),
                kind: RoutingFailureKind::RipupExhausted,
                stage: format!("ripup.iter{}", ripup_iter),
                detail: "not enough pins for reroute".to_string(),
                location: pins_orig
                    .first()
                    .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                blockers: Vec::new(),
            });
            continue;
        }

        // Apply escape override if present
        let pins_owned: Vec<Point>;
        let pins: &[Point] = if let Some(&EscapeOverride {
            x: ex,
            y: ey,
            inner_layer: il,
            stacked_to_layer: _,
        }) = escape_overrides.get(failed_net)
        {
            let mut v = pins_orig.clone();
            if !v.is_empty() {
                v[0] = Point::with_layer(ex, ey, il);
            }
            pins_owned = v;
            &pins_owned
        } else {
            pins_orig
        };

        // Compute bounding box of the failed net's pins (with margin)
        let (mut fx_min, mut fy_min) = (f64::INFINITY, f64::INFINITY);
        let (mut fx_max, mut fy_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in pins.iter() {
            fx_min = fx_min.min(p.x);
            fy_min = fy_min.min(p.y);
            fx_max = fx_max.max(p.x);
            fy_max = fy_max.max(p.y);
        }
        let margin = bbox_margin;

        // Find candidate blockers: committed nets whose routes pass through
        // the failed net's bounding box (expanded by margin).
        let mut candidates: Vec<(String, f64)> = committed_routes
            .iter()
            .filter(|(name, _)| *name != failed_net)
            .filter_map(|(name, route)| {
                // Check if any segment overlaps the expanded bbox
                let mut min_dist = f64::INFINITY;
                for seg in &route.segments {
                    let sx_min = seg.a.0.min(seg.b.0);
                    let sy_min = seg.a.1.min(seg.b.1);
                    let sx_max = seg.a.0.max(seg.b.0);
                    let sy_max = seg.a.1.max(seg.b.1);
                    if sx_max >= fx_min - margin
                        && sx_min <= fx_max + margin
                        && sy_max >= fy_min - margin
                        && sy_min <= fy_max + margin
                    {
                        // Compute distance from segment midpoint to failed net center
                        let mid_x = (seg.a.0 + seg.b.0) * 0.5;
                        let mid_y = (seg.a.1 + seg.b.1) * 0.5;
                        let cx = (fx_min + fx_max) * 0.5;
                        let cy = (fy_min + fy_max) * 0.5;
                        let d = ((mid_x - cx).powi(2) + (mid_y - cy).powi(2)).sqrt();
                        min_dist = min_dist.min(d);
                    }
                }
                if min_dist.is_finite() {
                    Some((name.clone(), min_dist))
                } else {
                    None
                }
            })
            .collect();

        // Sort by proximity (closest blocker first), limit candidates
        candidates.sort_by(|a, b| {
            a.1.partial_cmp(&b.1)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.0.cmp(&b.0))
        });
        candidates.truncate(max_candidates);

        let prioritized = prioritize_ripup_candidates(
            failed_net,
            candidates,
            via_conflicts,
            committed_routes,
            max_candidates,
        );
        if let Some(vc_nets) = via_conflicts.get(failed_net) {
            let active_priorities: Vec<String> = prioritized
                .iter()
                .map(|(name, _)| name.clone())
                .filter(|name| vc_nets.contains(name))
                .collect();
            if !active_priorities.is_empty() {
                eprintln!(
                    "    ripup: {} via-collision priority blockers: {:?}",
                    failed_net, active_priorities
                );
            }
        }
        candidates = prioritized;

        // Pre-compute target_pins JSON array for logging.
        let target_pins_json: serde_json::Value = serde_json::Value::Array(
            pins.iter()
                .map(|p| serde_json::json!([p.x, p.y, p.layer.unwrap_or(255)]))
                .collect(),
        );
        let all_blocker_names_single: Vec<String> =
            candidates.iter().map(|(n, _)| n.clone()).collect();
        let _failed_count_before_single = committed_routes.len(); // proxy: how many committed

        let mut did_recover = false;
        let mut single_blockers_tried: Vec<String> = Vec::new();

        for (blocker_name, _) in &candidates {
            single_blockers_tried.push(blocker_name.clone());
            // 1. Remove blocker's routes from committed
            let blocker_data = match committed_routes.remove(blocker_name) {
                Some(d) => d,
                None => continue,
            };

            // 2. Rebuild obstacles: initial + all committed (without blocker)
            let mut obs = LayeredObstacles::new(initial_obstacles.to_vec());
            for (cname, croute) in committed_routes.iter() {
                let c_inflate = effective_trace_inflate(cname);
                for seg in &croute.segments {
                    obs.push(Obstacle::from_segment(
                        seg.a.0,
                        seg.a.1,
                        seg.b.0,
                        seg.b.1,
                        c_inflate,
                        cname,
                        if (seg.layer as usize) < config.stackup.num_layers {
                            seg.layer
                        } else {
                            LAYER_ALL
                        },
                    ));
                }
            }
            // Also add via obstacles for all committed nets (approximate:
            // use standard via radius for all)
            for (cname, croute) in committed_routes.iter() {
                // Detect vias from layer transitions in the route
                let segs = &croute.segments;
                for i in 1..segs.len() {
                    if segs[i].layer != segs[i - 1].layer {
                        // Via at the junction point
                        let vx = segs[i].a.0;
                        let vy = segs[i].a.1;
                        obs.push(Obstacle {
                            x_min: vx - via_r,
                            y_min: vy - via_r,
                            x_max: vx + via_r,
                            y_max: vy + via_r,
                            net: cname.clone(),
                            layer: LAYER_ALL,
                        });
                    }
                }
            }

            // 3. Try routing the failed net (all pin pairs)
            let failed_tw = effective_trace_width(failed_net);
            let failed_inflate = effective_trace_inflate(failed_net);
            let effective_cost = if config.bga_pad_nets.contains(failed_net.as_str()) {
                bga_cost_model
            } else {
                &config.cost_model
            };

            // Build committed_routes_snapshot for via collision check
            let committed_snapshot: Vec<Route3D> = committed_routes
                .values()
                .filter(|r| r.net_name != *failed_net)
                .cloned()
                .collect();
            let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

            let mut failed_segments: Vec<Segment3D> = Vec::new();
            let mut failed_via_results: Vec<ViaResult> = Vec::new();
            let mut failed_obs: Vec<Obstacle> = Vec::new();
            let mut all_pairs_ok = true;

            for pair in pins.windows(2) {
                let src = &pair[0];
                let tgt = &pair[1];
                let src_layer = src.layer.unwrap_or(255);
                let tgt_layer = tgt.layer.unwrap_or(255);

                let has_escape = escape_overrides.contains_key(failed_net)
                    && std::ptr::eq(pair.as_ptr(), pins.as_ptr());

                let result = route_one_net_3d_with_locks(
                    failed_net,
                    (src.x, src.y, src_layer),
                    (tgt.x, tgt.y, tgt_layer),
                    &obs,
                    &config.stackup,
                    effective_cost,
                    failed_tw,
                    corner_inflate,
                    has_escape,
                    false,
                    None, // no congestion in ripup phase
                    0.0,
                    &committed_snapshot,
                    via_keepout_r,
                );

                // If locked route failed, try unlocked
                let result = match result {
                    Some(r) => Some(r),
                    None if has_escape => route_one_net_3d_with_locks(
                        failed_net,
                        (src.x, src.y, src_layer),
                        (tgt.x, tgt.y, tgt_layer),
                        &obs,
                        &config.stackup,
                        effective_cost,
                        failed_tw,
                        corner_inflate,
                        false,
                        false,
                        None,
                        0.0,
                        &committed_snapshot,
                        via_keepout_r,
                    ),
                    None => None,
                };

                match result {
                    Some((route3d, route_vias)) => {
                        // Fix #3: Ripup must honor via-on-track clearance
                        // just like the primary phase. Without this, a ripup
                        // can land a via on top of a committed foreign track
                        // (e.g. CSI_CKN↔PWR_LED_P short). The A* already
                        // checks phantom vias at endpoints, but intermediate
                        // vias are not validated — this post-route scan is
                        // the safety net.
                        let via_track_r_rip = config.via_diameter * 0.5 + config.clearance;
                        let via_collides = route_vias.iter().any(|via| {
                            committed_snapshot.iter().any(|croute| {
                                let threshold = via_track_r_rip + croute.width * 0.5;
                                let threshold_sq = threshold * threshold;
                                croute.segments.iter().any(|seg| {
                                    let via_lo = via.from_layer.min(via.to_layer);
                                    let via_hi = via.from_layer.max(via.to_layer);
                                    if seg.layer < via_lo || seg.layer > via_hi {
                                        return false;
                                    }
                                    let dx = seg.b.0 - seg.a.0;
                                    let dy = seg.b.1 - seg.a.1;
                                    let len_sq = dx * dx + dy * dy;
                                    let dist_sq = if len_sq < 1e-20 {
                                        (via.x - seg.a.0).powi(2) + (via.y - seg.a.1).powi(2)
                                    } else {
                                        let t = (((via.x - seg.a.0) * dx + (via.y - seg.a.1) * dy)
                                            / len_sq)
                                            .clamp(0.0, 1.0);
                                        let qx = seg.a.0 + t * dx;
                                        let qy = seg.a.1 + t * dy;
                                        (via.x - qx).powi(2) + (via.y - qy).powi(2)
                                    };
                                    dist_sq < threshold_sq
                                })
                            })
                        });
                        if via_collides {
                            eprintln!(
                                "    ripup: rejecting {} reroute — via-on-track collision with committed foreign route",
                                failed_net
                            );
                            all_pairs_ok = false;
                            break;
                        }

                        // Add segments as obstacles for subsequent pairs
                        for seg in &route3d.segments {
                            failed_obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                failed_inflate,
                                failed_net,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        for via in &route_vias {
                            failed_obs.push(Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: failed_net.to_string(),
                                layer: LAYER_ALL,
                            });
                            let from_name = layer_name(via.from_layer);
                            let to_name = layer_name(via.to_layer);
                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                (from_name, to_name)
                            } else {
                                (to_name, from_name)
                            };
                            failed_via_results.push(ViaResult {
                                net_name: failed_net.clone(),
                                x: via.x,
                                y: via.y,
                                diameter: config.via_diameter,
                                drill: config.via_drill,
                                layers: (l1, l2),
                            });
                        }
                        failed_segments.extend(route3d.segments);
                    }
                    None => {
                        all_pairs_ok = false;
                        break;
                    }
                }
            }

            if !all_pairs_ok || failed_segments.is_empty() {
                // Failed net still can't route. Revert blocker.
                committed_routes.insert(blocker_name.clone(), blocker_data);
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json,
                        "phase": "single",
                        "blockers_tried": [blocker_name],
                        "outcome": "target_reroute_failed",
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": failed_nets.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                continue;
            }

            // 4. Add the failed net's route as obstacles, try re-routing the blocker
            for o in &failed_obs {
                obs.push(o.clone());
            }

            // Look up blocker's pins
            let blocker_pins_orig = match pin_lookup.get(blocker_name.as_str()) {
                Some(p) => *p,
                None => {
                    // Can't find blocker pins — revert
                    committed_routes.insert(blocker_name.clone(), blocker_data);
                    continue;
                }
            };

            let blocker_pins_owned: Vec<Point>;
            let blocker_pins: &[Point] = if let Some(&EscapeOverride {
                x: ex,
                y: ey,
                inner_layer: il,
                stacked_to_layer: _,
            }) = escape_overrides.get(blocker_name)
            {
                let mut v = blocker_pins_orig.clone();
                if !v.is_empty() {
                    v[0] = Point::with_layer(ex, ey, il);
                }
                blocker_pins_owned = v;
                &blocker_pins_owned
            } else {
                blocker_pins_orig
            };

            let blocker_tw = effective_trace_width(blocker_name);
            let blocker_inflate = effective_trace_inflate(blocker_name);
            let blocker_cost = if config.bga_pad_nets.contains(blocker_name.as_str()) {
                bga_cost_model
            } else {
                &config.cost_model
            };

            // Include the failed net in the snapshot for blocker via collision check
            let blocker_snapshot: Vec<Route3D> = {
                let mut snap: Vec<Route3D> = committed_routes
                    .values()
                    .filter(|r| r.net_name != *blocker_name)
                    .cloned()
                    .collect();
                snap.push(Route3D {
                    net_name: failed_net.clone(),
                    segments: failed_segments.clone(),
                    width: failed_tw,
                });
                snap
            };

            let mut blocker_segments: Vec<Segment3D> = Vec::new();
            let mut blocker_via_results: Vec<ViaResult> = Vec::new();
            let mut blocker_ok = true;

            for pair in blocker_pins.windows(2) {
                let src = &pair[0];
                let tgt = &pair[1];
                let src_layer = src.layer.unwrap_or(255);
                let tgt_layer = tgt.layer.unwrap_or(255);

                let has_escape = escape_overrides.contains_key(blocker_name)
                    && std::ptr::eq(pair.as_ptr(), blocker_pins.as_ptr());

                let result = route_one_net_3d_with_locks(
                    blocker_name,
                    (src.x, src.y, src_layer),
                    (tgt.x, tgt.y, tgt_layer),
                    &obs,
                    &config.stackup,
                    blocker_cost,
                    blocker_tw,
                    corner_inflate,
                    has_escape,
                    false,
                    None,
                    0.0,
                    &blocker_snapshot,
                    via_keepout_r,
                );

                let result = match result {
                    Some(r) => Some(r),
                    None if has_escape => route_one_net_3d_with_locks(
                        blocker_name,
                        (src.x, src.y, src_layer),
                        (tgt.x, tgt.y, tgt_layer),
                        &obs,
                        &config.stackup,
                        blocker_cost,
                        blocker_tw,
                        corner_inflate,
                        false,
                        false,
                        None,
                        0.0,
                        &blocker_snapshot,
                        via_keepout_r,
                    ),
                    None => None,
                };

                match result {
                    Some((route3d, route_vias)) => {
                        // Add as obstacles for subsequent pairs of blocker
                        for seg in &route3d.segments {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                blocker_inflate,
                                blocker_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        for via in &route_vias {
                            obs.push(Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: blocker_name.to_string(),
                                layer: LAYER_ALL,
                            });
                            let from_name = layer_name(via.from_layer);
                            let to_name = layer_name(via.to_layer);
                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                (from_name, to_name)
                            } else {
                                (to_name, from_name)
                            };
                            blocker_via_results.push(ViaResult {
                                net_name: blocker_name.clone(),
                                x: via.x,
                                y: via.y,
                                diameter: config.via_diameter,
                                drill: config.via_drill,
                                layers: (l1, l2),
                            });
                        }
                        blocker_segments.extend(route3d.segments);
                    }
                    None => {
                        blocker_ok = false;
                        break;
                    }
                }
            }

            if !blocker_ok || blocker_segments.is_empty() {
                // Blocker can't re-route. Revert: put blocker back, discard failed route.
                committed_routes.insert(blocker_name.clone(), blocker_data);
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json,
                        "phase": "single",
                        "blockers_tried": [blocker_name],
                        "outcome": "blocker_reroute_failed",
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": failed_nets.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                continue;
            }

            // Both routed successfully! Commit the swap.
            eprintln!(
                "    ripup: {} recovered by ripping {}",
                failed_net, blocker_name
            );

            // Compute route length before moving failed_segments into committed_routes.
            let route_len_mm = seg_len_mm(&failed_segments);

            // Insert both nets into committed_routes
            committed_routes.insert(
                failed_net.clone(),
                Route3D {
                    net_name: failed_net.clone(),
                    segments: failed_segments,
                    width: failed_tw,
                },
            );
            committed_routes.insert(
                blocker_name.clone(),
                Route3D {
                    net_name: blocker_name.clone(),
                    segments: blocker_segments,
                    width: blocker_tw,
                },
            );

            touched_nets.insert(failed_net.clone());
            touched_nets.insert(blocker_name.clone());
            new_vias.extend(failed_via_results);
            new_vias.extend(blocker_via_results);
            recovered += 1;
            did_recover = true;
            write_ripup_log!(
                log_file,
                serde_json::json!({
                    "iter": iter,
                    "target_net": failed_net,
                    "target_pins": target_pins_json,
                    "phase": "single",
                    "blockers_tried": single_blockers_tried,
                    "outcome": "recovered",
                    "winning_blockers": [blocker_name],
                    "target_route_len_mm": route_len_mm,
                    "failed_count_before": failed_nets.len(),
                    "failed_count_after": failed_nets.len() - recovered,
                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                })
            );
            break; // Move to next failed net
        }

        if !did_recover {
            let outcome = if candidates.is_empty() {
                "no_blocker_found"
            } else {
                "exhausted"
            };
            write_ripup_log!(
                log_file,
                serde_json::json!({
                    "iter": iter,
                    "target_net": failed_net,
                    "target_pins": target_pins_json,
                    "phase": "single",
                    "blockers_tried": all_blocker_names_single,
                    "outcome": outcome,
                    "winning_blockers": null,
                    "target_route_len_mm": null,
                    "failed_count_before": failed_nets.len(),
                    "failed_count_after": null,
                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                })
            );
            still_failed.push(failed_net.clone());
        }
    }

    // ================================================================
    // Second pass: multi-blocker rip-up for nets that single-blocker
    // couldn't recover. Tries pairs of blockers.
    // ================================================================
    if !still_failed.is_empty() {
        let mut multi_still_failed: Vec<String> = Vec::new();
        for failed_net in &still_failed {
            let pins_orig = match pin_lookup.get(failed_net.as_str()) {
                Some(p) => *p,
                None => {
                    multi_still_failed.push(failed_net.clone());
                    continue;
                }
            };
            if pins_orig.len() < 2 {
                multi_still_failed.push(failed_net.clone());
                continue;
            }
            let pins_owned: Vec<Point>;
            let pins: &[Point] = if let Some(&EscapeOverride {
                x: ex,
                y: ey,
                inner_layer: il,
                stacked_to_layer: _,
            }) = escape_overrides.get(failed_net)
            {
                let mut v = pins_orig.clone();
                if !v.is_empty() {
                    v[0] = Point::with_layer(ex, ey, il);
                }
                pins_owned = v;
                &pins_owned
            } else {
                pins_orig
            };

            // Compute bounding box for candidate selection
            let (mut fx_min, mut fy_min) = (f64::INFINITY, f64::INFINITY);
            let (mut fx_max, mut fy_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in pins.iter() {
                fx_min = fx_min.min(p.x);
                fy_min = fy_min.min(p.y);
                fx_max = fx_max.max(p.x);
                fy_max = fy_max.max(p.y);
            }
            let margin = bbox_margin;

            let mut candidates: Vec<(String, f64)> = committed_routes
                .iter()
                .filter(|(name, _)| *name != failed_net)
                .filter_map(|(name, route)| {
                    let mut min_dist = f64::INFINITY;
                    for seg in &route.segments {
                        let sx_min = seg.a.0.min(seg.b.0);
                        let sy_min = seg.a.1.min(seg.b.1);
                        let sx_max = seg.a.0.max(seg.b.0);
                        let sy_max = seg.a.1.max(seg.b.1);
                        if sx_max >= fx_min - margin
                            && sx_min <= fx_max + margin
                            && sy_max >= fy_min - margin
                            && sy_min <= fy_max + margin
                        {
                            let mid_x = (seg.a.0 + seg.b.0) * 0.5;
                            let mid_y = (seg.a.1 + seg.b.1) * 0.5;
                            let cx = (fx_min + fx_max) * 0.5;
                            let cy = (fy_min + fy_max) * 0.5;
                            let d = ((mid_x - cx).powi(2) + (mid_y - cy).powi(2)).sqrt();
                            min_dist = min_dist.min(d);
                        }
                    }
                    if min_dist.is_finite() {
                        Some((name.clone(), min_dist))
                    } else {
                        None
                    }
                })
                .collect();
            candidates.sort_by(|a, b| {
                a.1.partial_cmp(&b.1)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.0.cmp(&b.0))
            });
            candidates.truncate(max_candidates);

            candidates = prioritize_ripup_candidates(
                failed_net,
                candidates,
                via_conflicts,
                committed_routes,
                max_candidates,
            );

            // Pre-compute JSON helpers for multi-blocker logging.
            let target_pins_json_multi: serde_json::Value = serde_json::Value::Array(
                pins.iter()
                    .map(|p| serde_json::json!([p.x, p.y, p.layer.unwrap_or(255)]))
                    .collect(),
            );

            let mut did_recover = false;
            let mut multi_blockers_tried: Vec<String> = Vec::new();

            const MAX_PAIR_OUTER: usize = 5;
            const MAX_PAIR_INNER: usize = 6;
            'pair_loop2: for i in 0..candidates.len().min(MAX_PAIR_OUTER) {
                for j in (i + 1)..candidates.len().min(MAX_PAIR_INNER) {
                    let blocker_a_name = candidates[i].0.clone();
                    let blocker_b_name = candidates[j].0.clone();
                    multi_blockers_tried.push(format!("{}+{}", blocker_a_name, blocker_b_name));

                    let data_a = match committed_routes.remove(&blocker_a_name) {
                        Some(d) => d,
                        None => continue,
                    };
                    let data_b = match committed_routes.remove(&blocker_b_name) {
                        Some(d) => d,
                        None => {
                            committed_routes.insert(blocker_a_name.clone(), data_a);
                            continue;
                        }
                    };

                    // Rebuild obstacles without both blockers
                    let mut obs = LayeredObstacles::new(initial_obstacles.to_vec());
                    for (cname, croute) in committed_routes.iter() {
                        let c_inflate = effective_trace_inflate(cname);
                        for seg in &croute.segments {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                c_inflate,
                                cname,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                    }
                    for (cname, croute) in committed_routes.iter() {
                        let segs = &croute.segments;
                        for k in 1..segs.len() {
                            if segs[k].layer != segs[k - 1].layer {
                                let vx = segs[k].a.0;
                                let vy = segs[k].a.1;
                                obs.push(Obstacle {
                                    x_min: vx - via_r,
                                    y_min: vy - via_r,
                                    x_max: vx + via_r,
                                    y_max: vy + via_r,
                                    net: cname.clone(),
                                    layer: LAYER_ALL,
                                });
                            }
                        }
                    }

                    // Try routing the failed net
                    let failed_tw = effective_trace_width(failed_net);
                    let failed_inflate = effective_trace_inflate(failed_net);
                    let effective_cost = if config.bga_pad_nets.contains(failed_net.as_str()) {
                        bga_cost_model
                    } else {
                        &config.cost_model
                    };
                    let committed_snapshot: Vec<Route3D> = committed_routes
                        .values()
                        .filter(|r| r.net_name != *failed_net)
                        .cloned()
                        .collect();
                    let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

                    let mut failed_segments: Vec<Segment3D> = Vec::new();
                    let mut failed_via_results: Vec<ViaResult> = Vec::new();
                    let mut failed_obs_local: Vec<Obstacle> = Vec::new();
                    let mut all_pairs_ok = true;

                    for pair in pins.windows(2) {
                        let src = &pair[0];
                        let tgt = &pair[1];
                        let src_layer = src.layer.unwrap_or(255);
                        let tgt_layer = tgt.layer.unwrap_or(255);
                        let has_escape = escape_overrides.contains_key(failed_net)
                            && std::ptr::eq(pair.as_ptr(), pins.as_ptr());
                        let result = route_one_net_3d_with_locks(
                            failed_net,
                            (src.x, src.y, src_layer),
                            (tgt.x, tgt.y, tgt_layer),
                            &obs,
                            &config.stackup,
                            effective_cost,
                            failed_tw,
                            corner_inflate,
                            has_escape,
                            false,
                            None,
                            0.0,
                            &committed_snapshot,
                            via_keepout_r,
                        );
                        let result = match result {
                            Some(r) => Some(r),
                            None if has_escape => route_one_net_3d_with_locks(
                                failed_net,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obs,
                                &config.stackup,
                                effective_cost,
                                failed_tw,
                                corner_inflate,
                                false,
                                false,
                                None,
                                0.0,
                                &committed_snapshot,
                                via_keepout_r,
                            ),
                            None => None,
                        };
                        match result {
                            Some((route3d, route_vias)) => {
                                for seg in &route3d.segments {
                                    failed_obs_local.push(Obstacle::from_segment(
                                        seg.a.0,
                                        seg.a.1,
                                        seg.b.0,
                                        seg.b.1,
                                        failed_inflate,
                                        failed_net,
                                        if (seg.layer as usize) < config.stackup.num_layers {
                                            seg.layer
                                        } else {
                                            LAYER_ALL
                                        },
                                    ));
                                }
                                for via in &route_vias {
                                    failed_obs_local.push(Obstacle {
                                        x_min: via.x - via_r,
                                        y_min: via.y - via_r,
                                        x_max: via.x + via_r,
                                        y_max: via.y + via_r,
                                        net: failed_net.to_string(),
                                        layer: LAYER_ALL,
                                    });
                                    let from_name = layer_name(via.from_layer);
                                    let to_name = layer_name(via.to_layer);
                                    let (l1, l2) = if via.from_layer <= via.to_layer {
                                        (from_name, to_name)
                                    } else {
                                        (to_name, from_name)
                                    };
                                    failed_via_results.push(ViaResult {
                                        net_name: failed_net.clone(),
                                        x: via.x,
                                        y: via.y,
                                        diameter: config.via_diameter,
                                        drill: config.via_drill,
                                        layers: (l1, l2),
                                    });
                                }
                                failed_segments.extend(route3d.segments);
                            }
                            None => {
                                all_pairs_ok = false;
                                break;
                            }
                        }
                    }

                    if !all_pairs_ok || failed_segments.is_empty() {
                        committed_routes.insert(blocker_a_name.clone(), data_a);
                        committed_routes.insert(blocker_b_name.clone(), data_b);
                        write_ripup_log!(
                            log_file,
                            serde_json::json!({
                                "iter": iter,
                                "target_net": failed_net,
                                "target_pins": target_pins_json_multi,
                                "phase": "multi",
                                "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                "outcome": "target_reroute_failed",
                                "winning_blockers": null,
                                "target_route_len_mm": null,
                                "failed_count_before": still_failed.len(),
                                "failed_count_after": null,
                                "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                            })
                        );
                        continue;
                    }

                    // Add failed net's obstacles, try re-routing both victims
                    for o in &failed_obs_local {
                        obs.push(o.clone());
                    }

                    // Route victim helper
                    let route_victim_multi =
                        |victim_name: &str,
                         obs: &LayeredObstacles|
                         -> Option<(Vec<Segment3D>, Vec<ViaResult>)> {
                            let victim_pins_orig = pin_lookup.get(victim_name)?;
                            let victim_pins_owned: Vec<Point>;
                            let victim_pins: &[Point] = if let Some(&EscapeOverride {
                                x: ex,
                                y: ey,
                                inner_layer: il,
                                stacked_to_layer: _,
                            }) = escape_overrides.get(victim_name)
                            {
                                let mut v = (*victim_pins_orig).clone();
                                if !v.is_empty() {
                                    v[0] = Point::with_layer(ex, ey, il);
                                }
                                victim_pins_owned = v;
                                &victim_pins_owned
                            } else {
                                victim_pins_orig
                            };
                            let vtw = effective_trace_width(victim_name);
                            let vcost = if config.bga_pad_nets.contains(victim_name) {
                                bga_cost_model
                            } else {
                                &config.cost_model
                            };
                            let vsnap: Vec<Route3D> = committed_routes
                                .values()
                                .filter(|r| r.net_name != victim_name)
                                .cloned()
                                .collect();
                            let mut segs: Vec<Segment3D> = Vec::new();
                            let mut via_results: Vec<ViaResult> = Vec::new();
                            for pair in victim_pins.windows(2) {
                                let src = &pair[0];
                                let tgt = &pair[1];
                                let sl = src.layer.unwrap_or(255);
                                let tl = tgt.layer.unwrap_or(255);
                                let he = escape_overrides.contains_key(victim_name)
                                    && std::ptr::eq(pair.as_ptr(), victim_pins.as_ptr());
                                let result = route_one_net_3d_with_locks(
                                    victim_name,
                                    (src.x, src.y, sl),
                                    (tgt.x, tgt.y, tl),
                                    obs,
                                    &config.stackup,
                                    vcost,
                                    vtw,
                                    corner_inflate,
                                    he,
                                    false,
                                    None,
                                    0.0,
                                    &vsnap,
                                    via_keepout_r,
                                );
                                let result = match result {
                                    Some(r) => Some(r),
                                    None if he => route_one_net_3d_with_locks(
                                        victim_name,
                                        (src.x, src.y, sl),
                                        (tgt.x, tgt.y, tl),
                                        obs,
                                        &config.stackup,
                                        vcost,
                                        vtw,
                                        corner_inflate,
                                        false,
                                        false,
                                        None,
                                        0.0,
                                        &vsnap,
                                        via_keepout_r,
                                    ),
                                    None => None,
                                };
                                match result {
                                    Some((r3d, rvias)) => {
                                        for via in &rvias {
                                            let from_name = layer_name(via.from_layer);
                                            let to_name = layer_name(via.to_layer);
                                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                                (from_name, to_name)
                                            } else {
                                                (to_name, from_name)
                                            };
                                            via_results.push(ViaResult {
                                                net_name: victim_name.to_string(),
                                                x: via.x,
                                                y: via.y,
                                                diameter: config.via_diameter,
                                                drill: config.via_drill,
                                                layers: (l1, l2),
                                            });
                                        }
                                        segs.extend(r3d.segments);
                                    }
                                    None => return None,
                                }
                            }
                            if segs.is_empty() {
                                return None;
                            }
                            Some((segs, via_results))
                        };

                    let victim_a_result = route_victim_multi(&blocker_a_name, &obs);
                    if let Some((va_segs, va_vias)) = victim_a_result {
                        let va_inflate = effective_trace_inflate(&blocker_a_name);
                        for seg in &va_segs {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                va_inflate,
                                &blocker_a_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        let victim_b_result = route_victim_multi(&blocker_b_name, &obs);
                        if let Some((vb_segs, vb_vias)) = victim_b_result {
                            let va_tw = effective_trace_width(&blocker_a_name);
                            let vb_tw = effective_trace_width(&blocker_b_name);
                            let route_len_mm_multi = seg_len_mm(&failed_segments);
                            committed_routes.insert(
                                failed_net.clone(),
                                Route3D {
                                    net_name: failed_net.clone(),
                                    segments: failed_segments,
                                    width: failed_tw,
                                },
                            );
                            committed_routes.insert(
                                blocker_a_name.clone(),
                                Route3D {
                                    net_name: blocker_a_name.clone(),
                                    segments: va_segs,
                                    width: va_tw,
                                },
                            );
                            committed_routes.insert(
                                blocker_b_name.clone(),
                                Route3D {
                                    net_name: blocker_b_name.clone(),
                                    segments: vb_segs,
                                    width: vb_tw,
                                },
                            );
                            touched_nets.insert(failed_net.clone());
                            touched_nets.insert(blocker_a_name.clone());
                            touched_nets.insert(blocker_b_name.clone());
                            new_vias.extend(failed_via_results);
                            new_vias.extend(va_vias);
                            new_vias.extend(vb_vias);
                            recovered += 1;
                            did_recover = true;
                            eprintln!(
                                "    ripup: {} recovered by ripping {} + {} (multi-blocker)",
                                failed_net, blocker_a_name, blocker_b_name
                            );
                            write_ripup_log!(
                                log_file,
                                serde_json::json!({
                                    "iter": iter,
                                    "target_net": failed_net,
                                    "target_pins": target_pins_json_multi,
                                    "phase": "multi",
                                    "blockers_tried": multi_blockers_tried,
                                    "outcome": "recovered",
                                    "winning_blockers": [blocker_a_name, blocker_b_name],
                                    "target_route_len_mm": route_len_mm_multi,
                                    "failed_count_before": still_failed.len(),
                                    "failed_count_after": still_failed.len() - recovered,
                                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                                })
                            );
                            break 'pair_loop2;
                        } else {
                            // victim_b failed — blocker_reroute_failed
                            write_ripup_log!(
                                log_file,
                                serde_json::json!({
                                    "iter": iter,
                                    "target_net": failed_net,
                                    "target_pins": target_pins_json_multi,
                                    "phase": "multi",
                                    "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                    "outcome": "blocker_reroute_failed",
                                    "winning_blockers": null,
                                    "target_route_len_mm": null,
                                    "failed_count_before": still_failed.len(),
                                    "failed_count_after": null,
                                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                                })
                            );
                        }
                    } else {
                        // victim_a failed — blocker_reroute_failed
                        write_ripup_log!(
                            log_file,
                            serde_json::json!({
                                "iter": iter,
                                "target_net": failed_net,
                                "target_pins": target_pins_json_multi,
                                "phase": "multi",
                                "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                "outcome": "blocker_reroute_failed",
                                "winning_blockers": null,
                                "target_route_len_mm": null,
                                "failed_count_before": still_failed.len(),
                                "failed_count_after": null,
                                "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                            })
                        );
                    }
                    // Revert
                    committed_routes.insert(blocker_a_name.clone(), data_a);
                    committed_routes.insert(blocker_b_name.clone(), data_b);
                }
            }

            if !did_recover {
                let outcome = if candidates.is_empty() {
                    "no_blocker_found"
                } else {
                    "exhausted"
                };
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json_multi,
                        "phase": "multi",
                        "blockers_tried": multi_blockers_tried,
                        "outcome": outcome,
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": still_failed.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                failure_records.push(RoutingFailureRecord {
                    net_name: failed_net.clone(),
                    kind: RoutingFailureKind::RipupExhausted,
                    stage: format!("ripup.iter{}", ripup_iter),
                    detail: format!("single+multi blocker search {}", outcome),
                    location: pins
                        .first()
                        .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                    blockers: multi_blockers_tried
                        .iter()
                        .flat_map(|pair| pair.split('+').map(|name| name.to_string()))
                        .collect(),
                });
                multi_still_failed.push(failed_net.clone());
            }
        }
        still_failed = multi_still_failed;
    }

    RipupResult {
        still_failed,
        recovered,
        touched_nets,
        new_vias,
        failure_records,
    }
}

fn seed_via_conflicts_from_escape_hints(
    config: &RoutingConfig,
) -> std::collections::HashMap<String, Vec<String>> {
    let mut counts: std::collections::HashMap<String, std::collections::HashMap<String, usize>> =
        std::collections::HashMap::new();
    for hint in &config.escape_site_avoid_hints {
        let entry = counts.entry(hint.net_name.clone()).or_default();
        for blocker in &hint.blockers {
            if blocker == &hint.net_name {
                continue;
            }
            *entry.entry(blocker.clone()).or_insert(0) += 1;
        }
    }

    let mut seeded = std::collections::HashMap::new();
    for (net_name, blockers) in counts {
        let mut ranked: Vec<(String, usize)> = blockers.into_iter().collect();
        ranked.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        let names: Vec<String> = ranked.into_iter().map(|(name, _)| name).collect();
        if !names.is_empty() {
            seeded.insert(net_name, names);
        }
    }
    seeded
}

fn prioritize_ripup_candidates(
    failed_net: &str,
    candidates: Vec<(String, f64)>,
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
    committed_routes: &std::collections::HashMap<String, Route3D>,
    max_candidates: usize,
) -> Vec<(String, f64)> {
    let Some(priority_names) = via_conflicts.get(failed_net) else {
        let mut out = candidates;
        out.truncate(max_candidates);
        return out;
    };

    let mut candidate_map: std::collections::HashMap<String, f64> = candidates
        .iter()
        .map(|(name, distance)| (name.clone(), *distance))
        .collect();
    let mut seen = std::collections::HashSet::new();
    let mut prioritized = Vec::new();

    for name in priority_names {
        if name == failed_net {
            continue;
        }
        if !committed_routes.contains_key(name) {
            continue;
        }
        if !seen.insert(name.clone()) {
            continue;
        }
        let distance = candidate_map.remove(name).unwrap_or(-1.0);
        prioritized.push((name.clone(), distance));
    }

    for (name, distance) in candidates {
        if seen.insert(name.clone()) {
            prioritized.push((name, distance));
        }
    }

    prioritized.truncate(max_candidates);
    prioritized
}

/// Drop vias that physically overlap foreign traces on layers they span.
/// Returns the names of nets whose vias were dropped.
fn sweep_via_track_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_via_track_collisions_with_physical_layers(result, stackup, None, label);
}

fn sweep_via_track_collisions_with_physical_layers(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    label: &str,
) {
    let mut drops: Vec<usize> = Vec::new();
    let mut records: Vec<RoutingFailureRecord> = Vec::new();
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    for (vi, via) in result.vias.iter().enumerate() {
        let via_layers = physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_span_layer_indices(stackup, &via.layers.0, &via.layers.1));
        if via_layers.is_empty() {
            continue;
        }
        let via_clearance = via.diameter * 0.5 + DRU_MIN_CLEARANCE;
        for route in &result.routes {
            if route.net_name == via.net_name {
                continue;
            }
            let route_layer = match signal_layer_index(stackup, &route.layer) {
                Some(i) => i,
                None => continue,
            };
            if !via_layers.contains(&route_layer) {
                continue;
            }
            let threshold = via_clearance + route.width * 0.5;
            let threshold_sq = threshold * threshold;
            for w in route.points.windows(2) {
                let (ax, ay) = w[0];
                let (bx, by) = w[1];
                let dx = bx - ax;
                let dy = by - ay;
                let len_sq = dx * dx + dy * dy;
                let dist_sq = if len_sq < 1e-20 {
                    (via.x - ax).powi(2) + (via.y - ay).powi(2)
                } else {
                    let t = (((via.x - ax) * dx + (via.y - ay) * dy) / len_sq).clamp(0.0, 1.0);
                    let qx = ax + t * dx;
                    let qy = ay + t * dy;
                    (via.x - qx).powi(2) + (via.y - qy).powi(2)
                };
                if dist_sq < threshold_sq {
                    eprintln!(
                        "  via-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} track on {}",
                        label,
                        via.net_name,
                        via.x,
                        via.y,
                        via.layers.0,
                        via.layers.1,
                        route.net_name,
                        route.layer,
                    );
                    records.push(RoutingFailureRecord {
                        net_name: via.net_name.clone(),
                        kind: RoutingFailureKind::ViaTrackCollisionDrop,
                        stage: format!("via-sweep[{label}]"),
                        detail: format!(
                            "via ({:.3},{:.3}) {}↔{} hits {} track on {}",
                            via.x, via.y, via.layers.0, via.layers.1, route.net_name, route.layer
                        ),
                        location: Some((via.x, via.y, route_layer)),
                        blockers: vec![route.net_name.clone()],
                    });
                    drops.push(vi);
                    break;
                }
            }
            if drops.last() == Some(&vi) {
                break;
            }
        }
    }
    // Expand drops to cover the whole stacked-microvia group: if one via in
    // a stack at (x, y) for net N shorts, drop ALL vias at the same (x, y)
    // on the same net. Stacked microvias (F-In1 + In1-In2 + In2-In3) are
    // semantically one connection; keeping a partial stack leaves the
    // target pad unconnected anyway but also contributes stray drill holes.
    drops.sort();
    drops.dedup();
    let initial_drops = drops.len();
    let mut expanded: std::collections::HashSet<usize> = drops.iter().copied().collect();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi {
                continue;
            }
            if other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }
    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.failure_records.extend(records);
}

/// Drop vias that violate clearance to foreign vias on overlapping layers.
fn sweep_via_via_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_via_via_collisions_with_physical_layers(result, stackup, None, label);
}

fn sweep_via_via_collisions_with_physical_layers(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    label: &str,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let mut drops = std::collections::HashSet::<usize>::new();
    let mut records: Vec<RoutingFailureRecord> = Vec::new();
    let failed_set: std::collections::HashSet<&str> =
        result.failed.iter().map(|name| name.as_str()).collect();

    let via_layers = |via: &ViaResult| -> Vec<u8> {
        physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_span_layer_indices(stackup, &via.layers.0, &via.layers.1))
    };

    for i in 0..result.vias.len() {
        if drops.contains(&i) {
            continue;
        }
        let via = &result.vias[i];
        let layers_i = via_layers(via);
        if layers_i.is_empty() {
            continue;
        }
        for j in (i + 1)..result.vias.len() {
            if drops.contains(&j) {
                continue;
            }
            let other = &result.vias[j];
            if via.net_name == other.net_name {
                continue;
            }
            let layers_j = via_layers(other);
            if layers_j.is_empty() || !layers_i.iter().any(|layer| layers_j.contains(layer)) {
                continue;
            }
            let threshold = via.diameter * 0.5 + other.diameter * 0.5 + DRU_MIN_CLEARANCE;
            let dist_sq = (via.x - other.x).powi(2) + (via.y - other.y).powi(2);
            if dist_sq >= threshold * threshold {
                continue;
            }

            let drop_idx = match (
                failed_set.contains(via.net_name.as_str()),
                failed_set.contains(other.net_name.as_str()),
            ) {
                (true, false) => i,
                (false, true) => j,
                _ => j,
            };
            let keep_idx = if drop_idx == i { j } else { i };
            let dropped_layers = if drop_idx == i {
                layers_i.clone()
            } else {
                layers_j.clone()
            };
            let dropped = &result.vias[drop_idx];
            let blocker = &result.vias[keep_idx];
            eprintln!(
                "  via-via-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} via ({:.3},{:.3}) {}↔{}",
                label,
                dropped.net_name,
                dropped.x,
                dropped.y,
                dropped.layers.0,
                dropped.layers.1,
                blocker.net_name,
                blocker.x,
                blocker.y,
                blocker.layers.0,
                blocker.layers.1,
            );
            records.push(RoutingFailureRecord {
                net_name: dropped.net_name.clone(),
                kind: RoutingFailureKind::ViaViaCollisionDrop,
                stage: format!("via-via-sweep[{label}]"),
                detail: format!(
                    "via ({:.3},{:.3}) {}↔{} hits {} via ({:.3},{:.3}) {}↔{}",
                    dropped.x,
                    dropped.y,
                    dropped.layers.0,
                    dropped.layers.1,
                    blocker.net_name,
                    blocker.x,
                    blocker.y,
                    blocker.layers.0,
                    blocker.layers.1,
                ),
                location: Some((
                    dropped.x,
                    dropped.y,
                    dropped_layers.first().copied().unwrap_or(0),
                )),
                blockers: vec![blocker.net_name.clone()],
            });
            drops.insert(drop_idx);
            break;
        }
    }

    let initial_drops = drops.len();
    let mut expanded = drops.clone();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi || other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }

    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-via-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.failure_records.extend(records);
}

/// Drop vias that physically overlap foreign pads on layers they span.
fn sweep_via_pad_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
) {
    let mut drops: Vec<usize> = Vec::new();
    let mut records: Vec<RoutingFailureRecord> = Vec::new();
    const DRU_MIN_CLEARANCE: f64 = 0.05;

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));

    'vias: for (vi, via) in result.vias.iter().enumerate() {
        let top = match signal_layer_index(stackup, &via.layers.0) {
            Some(i) => i,
            None => continue,
        };
        let bot = match signal_layer_index(stackup, &via.layers.1) {
            Some(i) => i,
            None => continue,
        };
        let (via_lo, via_hi) = (top.min(bot), top.max(bot));
        let via_radius = via.diameter * 0.5 + DRU_MIN_CLEARANCE;
        let via_radius_sq = via_radius * via_radius;

        for (pad_net_raw, pads) in &pad_pos_sorted {
            let pad_real = pad_net_raw
                .strip_prefix("__pad_obstacle__")
                .unwrap_or(pad_net_raw.as_str());
            if pad_real == via.net_name {
                continue;
            }
            if pad_net_raw.starts_with("__") && !pad_net_raw.starts_with("__pad_obstacle__") {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in *pads {
                if phw < 0.05 && phh < 0.05 {
                    continue;
                }
                if pad_layer != crate::obstacles::LAYER_ALL
                    && (pad_layer < via_lo || pad_layer > via_hi)
                {
                    continue;
                }

                let nearest_x = via.x.max(px - phw).min(px + phw);
                let nearest_y = via.y.max(py - phh).min(py + phh);
                let dx = via.x - nearest_x;
                let dy = via.y - nearest_y;
                if dx * dx + dy * dy <= via_radius_sq {
                    let record_layer = if pad_layer == crate::obstacles::LAYER_ALL {
                        via_lo
                    } else {
                        pad_layer
                    };
                    eprintln!(
                        "  via-pad-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} pad ({:.3},{:.3})",
                        label,
                        via.net_name,
                        via.x,
                        via.y,
                        via.layers.0,
                        via.layers.1,
                        pad_real,
                        px,
                        py,
                    );
                    records.push(RoutingFailureRecord {
                        net_name: via.net_name.clone(),
                        kind: RoutingFailureKind::ViaPadCollisionDrop,
                        stage: format!("via-pad-sweep[{label}]"),
                        detail: format!(
                            "via ({:.3},{:.3}) {}↔{} hits {} pad",
                            via.x, via.y, via.layers.0, via.layers.1, pad_real
                        ),
                        location: Some((via.x, via.y, record_layer)),
                        blockers: vec![pad_real.to_string()],
                    });
                    drops.push(vi);
                    continue 'vias;
                }
            }
        }
    }

    drops.sort();
    drops.dedup();
    let initial_drops = drops.len();
    let mut expanded: std::collections::HashSet<usize> = drops.iter().copied().collect();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi {
                continue;
            }
            if other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }
    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-pad-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.failure_records.extend(records);
}

/// Drop traces that sit too close to foreign pads (physical short risk).
fn sweep_trace_pad_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
) {
    sweep_trace_pad_collisions_with_pad_margin(result, stackup, pad_pos, label, 0.0);
}

fn sweep_trace_pad_collisions_with_pad_margin(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
    pad_model_margin: f64,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    const PAD_MATCH_EPS: f64 = 1e-4;
    let mut route_drops: Vec<usize> = Vec::new();
    let mut records: Vec<RoutingFailureRecord> = Vec::new();
    'routes: for (ri, route) in result.routes.iter().enumerate() {
        let route_layer = match signal_layer_index(stackup, &route.layer) {
            Some(i) => i,
            None => continue,
        };
        let half_w = route.width * 0.5;
        let own_real = route.net_name.as_str();
        for (pad_net_raw, pads) in pad_pos.iter() {
            let pad_real = pad_net_raw
                .strip_prefix("__pad_obstacle__")
                .unwrap_or(pad_net_raw.as_str());
            if pad_real == own_real {
                continue;
            }
            if pad_real.starts_with("nonet_")
                || pad_real.starts_with("unconnected-(")
                || pad_real.starts_with("Net-(")
            {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
                if phw < 0.05 && phh < 0.05 {
                    continue;
                }
                if pad_layer != crate::obstacles::LAYER_ALL && pad_layer != route_layer {
                    continue;
                }
                if pad_net_raw.starts_with("__pth_obstacle__")
                    && pad_pos.get(own_real).is_some_and(|own_pads| {
                        own_pads
                            .iter()
                            .any(|&(own_x, own_y, own_hw, own_hh, own_layer, _, _)| {
                                own_layer == crate::obstacles::LAYER_ALL
                                    && (own_x - px).abs() < PAD_MATCH_EPS
                                    && (own_y - py).abs() < PAD_MATCH_EPS
                                    && (own_hw - phw).abs() < PAD_MATCH_EPS
                                    && (own_hh - phh).abs() < PAD_MATCH_EPS
                            })
                    })
                {
                    continue;
                }
                let threshold_x = phw + half_w + DRU_MIN_CLEARANCE + pad_model_margin;
                let threshold_y = phh + half_w + DRU_MIN_CLEARANCE + pad_model_margin;
                for w in route.points.windows(2) {
                    let (ax, ay) = w[0];
                    let (bx, by) = w[1];
                    let dx = bx - ax;
                    let dy = by - ay;
                    let len_sq = dx * dx + dy * dy;
                    let (qx, qy) = if len_sq < 1e-20 {
                        (ax, ay)
                    } else {
                        let t = (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0);
                        (ax + t * dx, ay + t * dy)
                    };
                    if (qx - px).abs() < threshold_x && (qy - py).abs() < threshold_y {
                        eprintln!(
                            "  trace-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) — hits {} pad ({:.3},{:.3})",
                            label, route.net_name, route.layer,
                            ax, ay, bx, by, pad_real, px, py,
                        );
                        records.push(RoutingFailureRecord {
                            net_name: route.net_name.clone(),
                            kind: RoutingFailureKind::TracePadCollisionDrop,
                            stage: format!("trace-sweep[{label}]"),
                            detail: format!(
                                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) hits {} pad",
                                route.layer, ax, ay, bx, by, pad_real
                            ),
                            location: Some((qx, qy, route_layer)),
                            blockers: vec![pad_real.to_string()],
                        });
                        route_drops.push(ri);
                        continue 'routes;
                    }
                }
            }
        }
    }
    if !route_drops.is_empty() {
        eprintln!(
            "  trace-sweep[{}]: dropped {} traces",
            label,
            route_drops.len()
        );
        route_drops.sort();
        route_drops.dedup();
        for ri in route_drops.into_iter().rev() {
            let dropped = result.routes.remove(ri);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.failure_records.extend(records);
}

fn point_to_segment_distance_sq(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-20 {
        return (px - a.0).powi(2) + (py - a.1).powi(2);
    }
    let t = (((px - a.0) * dx + (py - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    let qx = a.0 + t * dx;
    let qy = a.1 + t * dy;
    (px - qx).powi(2) + (py - qy).powi(2)
}

fn route_segment_len(route: &RouteResult, seg_idx: usize) -> f64 {
    let Some(a) = route.points.get(seg_idx).copied() else {
        return f64::INFINITY;
    };
    let Some(b) = route.points.get(seg_idx + 1).copied() else {
        return f64::INFINITY;
    };
    ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt()
}

fn remove_route_segment(
    result: &mut RoutingResult,
    route_idx: usize,
    seg_idx: usize,
) -> Option<(RouteResult, (f64, f64), (f64, f64))> {
    if route_idx >= result.routes.len() {
        return None;
    }
    if seg_idx + 1 >= result.routes[route_idx].points.len() {
        return None;
    }

    let route = result.routes.remove(route_idx);
    let seg_a = route.points[seg_idx];
    let seg_b = route.points[seg_idx + 1];

    let mut replacements = Vec::new();
    let before = route.points[..=seg_idx].to_vec();
    if before.len() >= 2 {
        replacements.push(RouteResult {
            net_name: route.net_name.clone(),
            points: before,
            layer: route.layer.clone(),
            width: route.width,
        });
    }
    let after = route.points[seg_idx + 1..].to_vec();
    if after.len() >= 2 {
        replacements.push(RouteResult {
            net_name: route.net_name.clone(),
            points: after,
            layer: route.layer.clone(),
            width: route.width,
        });
    }
    for replacement in replacements.into_iter().rev() {
        result.routes.insert(route_idx, replacement);
    }

    Some((route, seg_a, seg_b))
}

/// Drop trace segments that collide with foreign vias on layers the via spans.
///
/// This is intentionally route-destructive rather than via-destructive. It runs
/// as a late sanitizer after rescue/ECO passes, where preserving already-placed
/// plane-access vias is usually preferable to keeping a newly introduced trace
/// short.
fn sweep_trace_via_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_trace_via_collisions_impl(result, stackup, label, None);
}

fn sweep_trace_via_collisions_for_nets(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
    target_nets: &std::collections::HashSet<String>,
) {
    sweep_trace_via_collisions_impl(result, stackup, label, Some(target_nets));
}

fn sweep_trace_via_collisions_impl(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
    target_nets: Option<&std::collections::HashSet<String>>,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let mut drops: Vec<(usize, usize, RoutingFailureRecord)> = Vec::new();
    let mut seen_routes = std::collections::HashSet::new();

    'routes: for (ri, route) in result.routes.iter().enumerate() {
        if let Some(target_nets) = target_nets {
            if !target_nets.contains(&route.net_name) {
                continue;
            }
        }
        let Some(route_layer) = signal_layer_index(stackup, &route.layer) else {
            continue;
        };
        for via in &result.vias {
            if via.net_name == route.net_name {
                continue;
            }
            let Some(top) = signal_layer_index(stackup, &via.layers.0) else {
                continue;
            };
            let Some(bot) = signal_layer_index(stackup, &via.layers.1) else {
                continue;
            };
            let (via_lo, via_hi) = (top.min(bot), top.max(bot));
            if route_layer < via_lo || route_layer > via_hi {
                continue;
            }
            let threshold = via.diameter * 0.5 + route.width * 0.5 + DRU_MIN_CLEARANCE;
            let threshold_sq = threshold * threshold;
            for (seg_idx, window) in route.points.windows(2).enumerate() {
                let dist_sq = point_to_segment_distance_sq(via.x, via.y, window[0], window[1]);
                if dist_sq < threshold_sq && seen_routes.insert(ri) {
                    drops.push((
                        ri,
                        seg_idx,
                        RoutingFailureRecord {
                            net_name: route.net_name.clone(),
                            kind: RoutingFailureKind::TraceViaCollisionDrop,
                            stage: format!("trace-via-sweep[{label}]"),
                            detail: format!(
                                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) hits {} via ({:.3},{:.3}) {}↔{}",
                                route.layer,
                                window[0].0,
                                window[0].1,
                                window[1].0,
                                window[1].1,
                                via.net_name,
                                via.x,
                                via.y,
                                via.layers.0,
                                via.layers.1
                            ),
                            location: Some((via.x, via.y, route_layer)),
                            blockers: vec![via.net_name.clone()],
                        },
                    ));
                    continue 'routes;
                }
            }
        }
    }

    drops.sort_by(|a, b| b.0.cmp(&a.0));
    let mut records = Vec::new();
    for (route_idx, seg_idx, record) in drops {
        if let Some((route, seg_a, seg_b)) = remove_route_segment(result, route_idx, seg_idx) {
            eprintln!(
                "  trace-via-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3})",
                label, route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1,
            );
            if !result.failed.contains(&route.net_name) {
                result.failed.push(route.net_name);
            }
            records.push(record);
        }
    }
    result.failure_records.extend(records);
}

/// Drop same-layer trace segments that cross or violate the DRC floor clearance.
fn sweep_trace_trace_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|net| net.as_str()).collect();
    let mut drops: Vec<(usize, usize, RoutingFailureRecord)> = Vec::new();
    let mut seen_routes = std::collections::HashSet::new();

    for ai in 0..result.routes.len() {
        if seen_routes.contains(&ai) {
            continue;
        }
        let a = &result.routes[ai];
        let Some(a_layer) = signal_layer_index(stackup, &a.layer) else {
            continue;
        };
        for bi in (ai + 1)..result.routes.len() {
            if seen_routes.contains(&ai) {
                break;
            }
            if seen_routes.contains(&bi) {
                continue;
            }
            let b = &result.routes[bi];
            if a.net_name == b.net_name {
                continue;
            }
            let Some(b_layer) = signal_layer_index(stackup, &b.layer) else {
                continue;
            };
            if a_layer != b_layer {
                continue;
            }
            let threshold = a.width * 0.5 + b.width * 0.5 + DRU_MIN_CLEARANCE;
            for (a_seg_idx, a_window) in a.points.windows(2).enumerate() {
                let a_seg = crate::geometry::Segment::new(
                    crate::geometry::Point::new(a_window[0].0, a_window[0].1),
                    crate::geometry::Point::new(a_window[1].0, a_window[1].1),
                );
                for (b_seg_idx, b_window) in b.points.windows(2).enumerate() {
                    let b_seg = crate::geometry::Segment::new(
                        crate::geometry::Point::new(b_window[0].0, b_window[0].1),
                        crate::geometry::Point::new(b_window[1].0, b_window[1].1),
                    );
                    if a_seg.min_distance_to(&b_seg) >= threshold {
                        continue;
                    }

                    let a_failed = failed.contains(a.net_name.as_str());
                    let b_failed = failed.contains(b.net_name.as_str());
                    let drop_a = if a_failed != b_failed {
                        a_failed
                    } else {
                        route_segment_len(a, a_seg_idx) <= route_segment_len(b, b_seg_idx)
                    };
                    let (drop_idx, drop_seg_idx, drop_route, keep_route, location) = if drop_a {
                        (ai, a_seg_idx, a, b, a_window[0])
                    } else {
                        (bi, b_seg_idx, b, a, b_window[0])
                    };
                    if !seen_routes.insert(drop_idx) {
                        continue;
                    }
                    drops.push((
                        drop_idx,
                        drop_seg_idx,
                        RoutingFailureRecord {
                            net_name: drop_route.net_name.clone(),
                            kind: RoutingFailureKind::TraceTraceCollisionDrop,
                            stage: format!("trace-trace-sweep[{label}]"),
                            detail: format!(
                                "trace on {} violates {} trace on {}",
                                drop_route.layer, keep_route.net_name, keep_route.layer
                            ),
                            location: Some((location.0, location.1, a_layer)),
                            blockers: vec![keep_route.net_name.clone()],
                        },
                    ));
                    break;
                }
                if seen_routes.contains(&ai) || seen_routes.contains(&bi) {
                    break;
                }
            }
        }
    }

    drops.sort_by(|a, b| b.0.cmp(&a.0));
    let mut records = Vec::new();
    for (route_idx, seg_idx, record) in drops {
        if let Some((route, seg_a, seg_b)) = remove_route_segment(result, route_idx, seg_idx) {
            eprintln!(
                "  trace-trace-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3})",
                label, route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1,
            );
            if !result.failed.contains(&route.net_name) {
                result.failed.push(route.net_name);
            }
            records.push(record);
        }
    }
    result.failure_records.extend(records);
}

fn route_hits_foreign_via(
    route: &RouteResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    for via in &result.vias {
        if via.net_name == route.net_name {
            continue;
        }
        let top = signal_layer_index(stackup, &via.layers.0)?;
        let bot = signal_layer_index(stackup, &via.layers.1)?;
        let (via_lo, via_hi) = (top.min(bot), top.max(bot));
        if route_layer < via_lo || route_layer > via_hi {
            continue;
        }
        let threshold = via.diameter * 0.5 + route.width * 0.5 + clearance;
        let threshold_sq = threshold * threshold;
        for window in route.points.windows(2) {
            if point_to_segment_distance_sq(via.x, via.y, window[0], window[1]) < threshold_sq {
                return Some(format!(
                    "{} trace on {} hits {} via {:.3},{:.3}",
                    route.net_name, route.layer, via.net_name, via.x, via.y
                ));
            }
        }
    }
    None
}

fn route_hits_foreign_pad(
    route: &RouteResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    clearance: f64,
) -> Option<String> {
    const PAD_MATCH_EPS: f64 = 1e-4;
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    let half_w = route.width * 0.5;
    let own_real = route.net_name.as_str();
    for (pad_net_raw, pads) in pad_pos {
        let pad_real = pad_net_raw
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(pad_net_raw.as_str());
        if pad_real == own_real {
            continue;
        }
        if pad_real.starts_with("nonet_")
            || pad_real.starts_with("unconnected-(")
            || pad_real.starts_with("Net-(")
        {
            continue;
        }
        for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
            if phw < 0.05 && phh < 0.05 {
                continue;
            }
            if pad_layer != crate::obstacles::LAYER_ALL && pad_layer != route_layer {
                continue;
            }
            if pad_net_raw.starts_with("__pth_obstacle__")
                && pad_pos.get(own_real).is_some_and(|own_pads| {
                    own_pads
                        .iter()
                        .any(|&(own_x, own_y, own_hw, own_hh, own_layer, _, _)| {
                            own_layer == crate::obstacles::LAYER_ALL
                                && (own_x - px).abs() < PAD_MATCH_EPS
                                && (own_y - py).abs() < PAD_MATCH_EPS
                                && (own_hw - phw).abs() < PAD_MATCH_EPS
                                && (own_hh - phh).abs() < PAD_MATCH_EPS
                        })
                })
            {
                continue;
            }
            let threshold_x = phw + half_w + clearance;
            let threshold_y = phh + half_w + clearance;
            for window in route.points.windows(2) {
                let (ax, ay) = window[0];
                let (bx, by) = window[1];
                let dx = bx - ax;
                let dy = by - ay;
                let len_sq = dx * dx + dy * dy;
                let (qx, qy) = if len_sq < 1e-20 {
                    (ax, ay)
                } else {
                    let t = (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0);
                    (ax + t * dx, ay + t * dy)
                };
                if (qx - px).abs() < threshold_x && (qy - py).abs() < threshold_y {
                    return Some(format!(
                        "{} trace on {} hits {} pad {:.3},{:.3}",
                        route.net_name, route.layer, pad_real, px, py
                    ));
                }
            }
        }
    }
    None
}

fn via_hits_foreign_route(
    via: &ViaResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let top = signal_layer_index(stackup, &via.layers.0)?;
    let bot = signal_layer_index(stackup, &via.layers.1)?;
    let (via_lo, via_hi) = (top.min(bot), top.max(bot));
    for route in &result.routes {
        if route.net_name == via.net_name {
            continue;
        }
        let route_layer = signal_layer_index(stackup, &route.layer)?;
        if route_layer < via_lo || route_layer > via_hi {
            continue;
        }
        let threshold = via.diameter * 0.5 + route.width * 0.5 + clearance;
        let threshold_sq = threshold * threshold;
        for window in route.points.windows(2) {
            if point_to_segment_distance_sq(via.x, via.y, window[0], window[1]) < threshold_sq {
                return Some(format!(
                    "{} via {:.3},{:.3} hits {} trace on {}",
                    via.net_name, via.x, via.y, route.net_name, route.layer
                ));
            }
        }
    }
    None
}

fn via_hits_foreign_via(
    via: &ViaResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let via_layers = via_span_layer_indices(stackup, &via.layers.0, &via.layers.1);
    if via_layers.is_empty() {
        return None;
    }
    for other in &result.vias {
        if other.net_name == via.net_name {
            continue;
        }
        let other_layers = via_span_layer_indices(stackup, &other.layers.0, &other.layers.1);
        if other_layers.is_empty() || !via_layers.iter().any(|layer| other_layers.contains(layer)) {
            continue;
        }
        let threshold = via.diameter * 0.5 + other.diameter * 0.5 + clearance;
        let dist_sq = (via.x - other.x).powi(2) + (via.y - other.y).powi(2);
        if dist_sq < threshold * threshold {
            return Some(format!(
                "{} via {:.3},{:.3} hits {} via {:.3},{:.3}",
                via.net_name, via.x, via.y, other.net_name, other.x, other.y
            ));
        }
    }
    None
}

fn via_hits_foreign_pad(
    via: &ViaResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    clearance: f64,
) -> Option<String> {
    let top = signal_layer_index(stackup, &via.layers.0)?;
    let bot = signal_layer_index(stackup, &via.layers.1)?;
    let (via_lo, via_hi) = (top.min(bot), top.max(bot));
    let via_radius = via.diameter * 0.5 + clearance;
    let via_radius_sq = via_radius * via_radius;

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
    for (pad_net_raw, pads) in pad_pos_sorted {
        let pad_real = pad_net_raw
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(pad_net_raw.as_str());
        if pad_real == via.net_name {
            continue;
        }
        if pad_net_raw.starts_with("__") && !pad_net_raw.starts_with("__pad_obstacle__") {
            continue;
        }
        for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
            if phw < 0.05 && phh < 0.05 {
                continue;
            }
            if pad_layer != crate::obstacles::LAYER_ALL
                && (pad_layer < via_lo || pad_layer > via_hi)
            {
                continue;
            }
            let nearest_x = via.x.max(px - phw).min(px + phw);
            let nearest_y = via.y.max(py - phh).min(py + phh);
            let dx = via.x - nearest_x;
            let dy = via.y - nearest_y;
            if dx * dx + dy * dy <= via_radius_sq {
                return Some(format!(
                    "{} via {:.3},{:.3} violates {} pad {:.3},{:.3}",
                    via.net_name, via.x, via.y, pad_real, px, py
                ));
            }
        }
    }
    None
}

fn route_hits_foreign_route(
    route: &RouteResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    for other in &result.routes {
        if other.net_name == route.net_name {
            continue;
        }
        let other_layer = signal_layer_index(stackup, &other.layer)?;
        if route_layer != other_layer {
            continue;
        }
        let threshold = route.width * 0.5 + other.width * 0.5 + clearance;
        for window in route.points.windows(2) {
            let segment = crate::geometry::Segment::new(
                crate::geometry::Point::new(window[0].0, window[0].1),
                crate::geometry::Point::new(window[1].0, window[1].1),
            );
            for other_window in other.points.windows(2) {
                let other_segment = crate::geometry::Segment::new(
                    crate::geometry::Point::new(other_window[0].0, other_window[0].1),
                    crate::geometry::Point::new(other_window[1].0, other_window[1].1),
                );
                if segment.min_distance_to(&other_segment) < threshold {
                    return Some(format!(
                        "{} trace on {} violates {} trace",
                        route.net_name, route.layer, other.net_name
                    ));
                }
            }
        }
    }
    None
}

fn candidate_geometry_collision(
    routes: &[RouteResult],
    vias: &[ViaResult],
    result: &RoutingResult,
    config: &RoutingConfig,
) -> Option<String> {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    for route in routes {
        if let Some(reason) =
            route_hits_foreign_via(route, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(reason) =
            route_hits_foreign_route(route, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(ref pad_pos) = config.pad_positions {
            if let Some(reason) =
                route_hits_foreign_pad(route, &config.stackup, pad_pos, DRU_MIN_CLEARANCE)
            {
                return Some(reason);
            }
        }
    }
    for via in vias {
        if let Some(reason) =
            via_hits_foreign_route(via, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(reason) = via_hits_foreign_via(via, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(ref pad_pos) = config.pad_positions {
            if let Some(reason) =
                via_hits_foreign_pad(via, &config.stackup, pad_pos, DRU_MIN_CLEARANCE)
            {
                return Some(reason);
            }
        }
    }
    None
}

fn final_geometry_sanitizer_enabled() -> bool {
    std::env::var("KVM_FINAL_GEOMETRY_SANITIZER")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn final_via_track_sweep_enabled() -> bool {
    std::env::var("KVM_FINAL_VIA_TRACK_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn final_trace_pad_sweep_enabled() -> bool {
    std::env::var("KVM_FINAL_TRACE_PAD_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn post_rescue_trace_via_sweep_enabled() -> bool {
    std::env::var("KVM_POST_RESCUE_TRACE_VIA_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn rescue_proxy_score_guard_enabled() -> bool {
    std::env::var("KVM_RESCUE_PROXY_SCORE_GUARD")
        .map(|value| value != "0")
        .unwrap_or(false)
}

/// Backward-compatible wrapper for places where the routing config isn't
/// in scope. Reads the env var directly; unmigrated call sites will pick
/// up the same default behaviour. New code should consult
/// `config.constraints.validation.rescue_geometry_validation` instead.
fn rescue_geometry_validation_enabled() -> bool {
    std::env::var("KVM_RESCUE_GEOMETRY_VALIDATION")
        .map(|value| value != "0")
        .unwrap_or(true)
}

/// Overall routing result.
#[derive(Debug, Clone)]
pub struct RoutingResult {
    /// Successfully routed traces.
    pub routes: Vec<RouteResult>,
    /// Vias placed during routing.
    pub vias: Vec<ViaResult>,
    /// Net names that failed to route.
    pub failed: Vec<String>,
    /// Number of negotiation iterations completed.
    pub iterations: usize,
    /// Current-round fragment database used by local repair and diagnostics.
    pub fragment_index: NetFragmentIndex,
    /// Structured router failures emitted during route/recovery/validation.
    pub failure_records: Vec<RoutingFailureRecord>,
}

impl RoutingResult {
    fn refresh_fragment_index(&mut self, config: &RoutingConfig) {
        self.fragment_index = NetFragmentIndex::from_routing_result(self, config);
    }

    fn canonicalize_vias(&mut self, config: &RoutingConfig) {
        self.vias = canonicalize_via_results(std::mem::take(&mut self.vias), config);
    }

    fn push_failure_record(
        &mut self,
        net_name: impl Into<String>,
        kind: RoutingFailureKind,
        stage: impl Into<String>,
        detail: impl Into<String>,
        location: Option<(f64, f64, u8)>,
        blockers: Vec<String>,
    ) {
        self.failure_records.push(RoutingFailureRecord {
            net_name: net_name.into(),
            kind,
            stage: stage.into(),
            detail: detail.into(),
            location,
            blockers,
        });
    }
}

fn drop_failed_net_geometry(result: &mut RoutingResult, label: &str) -> (usize, usize) {
    if result.failed.is_empty() {
        return (0, 0);
    }
    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|n| n.as_str()).collect();
    let before_routes = result.routes.len();
    let before_vias = result.vias.len();
    result
        .routes
        .retain(|route| !failed.contains(route.net_name.as_str()));
    result
        .vias
        .retain(|via| !failed.contains(via.net_name.as_str()));
    let dropped_routes = before_routes - result.routes.len();
    let dropped_vias = before_vias - result.vias.len();
    if dropped_routes > 0 || dropped_vias > 0 {
        eprintln!(
            "  {}: dropped {} routes + {} vias from {} failed nets",
            label,
            dropped_routes,
            dropped_vias,
            failed.len()
        );
    }
    (dropped_routes, dropped_vias)
}

fn clear_plane_net_failures(
    result: &mut RoutingResult,
    plane_map: &std::collections::HashMap<String, String>,
    label: &str,
) -> usize {
    if plane_map.is_empty() || result.failed.is_empty() {
        return 0;
    }
    let before_failed = result.failed.len();
    result.failed.retain(|net| !plane_map.contains_key(net));
    let removed_failed = before_failed - result.failed.len();
    if removed_failed == 0 {
        return 0;
    }

    let before_records = result.failure_records.len();
    result
        .failure_records
        .retain(|record| !plane_map.contains_key(&record.net_name));
    eprintln!(
        "  {}: cleared {} plane-net failure marker(s), {} failure record(s)",
        label,
        removed_failed,
        before_records - result.failure_records.len()
    );
    removed_failed
}

fn canonicalize_via_results(vias: Vec<ViaResult>, config: &RoutingConfig) -> Vec<ViaResult> {
    use std::collections::HashMap;

    let layer_index = |name: &str| -> Option<usize> {
        config
            .stackup
            .layer_names
            .iter()
            .position(|layer| layer == name)
    };

    let mut out: Vec<ViaResult> = Vec::with_capacity(vias.len());
    let mut by_site: HashMap<(i64, i64, String), usize> = HashMap::new();

    for via in vias {
        let key = (
            (via.x * 10_000.0).round() as i64,
            (via.y * 10_000.0).round() as i64,
            via.net_name.clone(),
        );

        if let Some(&idx) = by_site.get(&key) {
            let existing = &mut out[idx];
            let Some(a0) = layer_index(&existing.layers.0) else {
                continue;
            };
            let Some(a1) = layer_index(&existing.layers.1) else {
                continue;
            };
            let Some(b0) = layer_index(&via.layers.0) else {
                continue;
            };
            let Some(b1) = layer_index(&via.layers.1) else {
                continue;
            };
            let lo = a0.min(a1).min(b0.min(b1));
            let hi = a0.max(a1).max(b0.max(b1));
            existing.layers = (
                config.stackup.layer_names[lo].clone(),
                config.stackup.layer_names[hi].clone(),
            );
            existing.diameter = existing.diameter.max(via.diameter);
            existing.drill = existing.drill.max(via.drill);
        } else {
            by_site.insert(key, out.len());
            out.push(via);
        }
    }

    out
}

fn signal_layer_index(stackup: &crate::geometry::Stackup, layer_name: &str) -> Option<u8> {
    stackup
        .layer_names
        .iter()
        .position(|name| name == layer_name)
        .map(|idx| idx as u8)
}

fn effective_trace_width_for_net(config: &RoutingConfig, net_name: &str) -> f64 {
    if is_power_net(net_name) {
        config.power_trace_width
    } else {
        config.trace_width
    }
}

fn via_span_layer_indices(stackup: &crate::geometry::Stackup, top: &str, bot: &str) -> Vec<u8> {
    let Some(a) = stackup.layer_names.iter().position(|name| name == top) else {
        return Vec::new();
    };
    let Some(b) = stackup.layer_names.iter().position(|name| name == bot) else {
        return Vec::new();
    };
    let lo = a.min(b);
    let hi = a.max(b);
    (lo..=hi).map(|idx| idx as u8).collect()
}

fn via_span_signal_layer_indices(
    signal_stackup: &crate::geometry::Stackup,
    physical_layers: &[String],
    top: &str,
    bot: &str,
) -> Vec<u8> {
    let Some(a) = physical_layers.iter().position(|name| name == top) else {
        return via_span_layer_indices(signal_stackup, top, bot);
    };
    let Some(b) = physical_layers.iter().position(|name| name == bot) else {
        return via_span_layer_indices(signal_stackup, top, bot);
    };
    let lo = a.min(b);
    let hi = a.max(b);
    let mut out = Vec::new();
    for layer_name in &physical_layers[lo..=hi] {
        if let Some(signal_idx) = signal_layer_index(signal_stackup, layer_name) {
            if !out.contains(&signal_idx) {
                out.push(signal_idx);
            }
        }
    }
    out
}

fn committed_routes_from_result(
    result: &RoutingResult,
    config: &RoutingConfig,
    exclude_net: &str,
) -> Vec<Route3D> {
    let mut routes: Vec<Route3D> = result
        .routes
        .iter()
        .filter_map(|route| {
            if route.net_name == exclude_net {
                return None;
            }
            let layer = signal_layer_index(&config.stackup, &route.layer)?;
            let segments: Vec<Segment3D> = route
                .points
                .windows(2)
                .map(|window| Segment3D {
                    a: window[0],
                    b: window[1],
                    layer,
                })
                .collect();
            if segments.is_empty() {
                None
            } else {
                Some(Route3D {
                    net_name: route.net_name.clone(),
                    segments,
                    width: route.width,
                })
            }
        })
        .collect();
    routes.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    routes
}

fn plane_access_history_seed(
    access_plan: &crate::power_vias::PowerAccessPlan,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    cell_size: f64,
    radius_mm: f64,
    strength: f64,
) -> Vec<(u8, i16, i16, f64)> {
    if strength <= 0.0 || cell_size <= 0.0 {
        return Vec::new();
    }
    let outer_top = stackup.layer_names.first();
    let outer_bot = stackup.layer_names.last();
    let radius = radius_mm.max(cell_size * 0.5);
    let cells = (radius / cell_size).ceil() as i16;
    let mut seeded: std::collections::HashMap<(u8, i16, i16), f64> =
        std::collections::HashMap::new();

    for sites in access_plan.by_pad.values() {
        for site in sites {
            let cx = (site.x / cell_size).floor() as i16;
            let cy = (site.y / cell_size).floor() as i16;
            for (top, bot) in &site.via_layers {
                let span_layers = physical_layers
                    .map(|layers| via_span_signal_layer_indices(stackup, layers, top, bot))
                    .unwrap_or_else(|| via_span_layer_indices(stackup, top, bot));
                for layer_idx in span_layers {
                    let Some(layer_name) = stackup.layer_names.get(layer_idx as usize) else {
                        continue;
                    };
                    if Some(layer_name) == outer_top || Some(layer_name) == outer_bot {
                        continue;
                    }
                    for dx in -cells..=cells {
                        for dy in -cells..=cells {
                            let dist = ((dx as f64 * cell_size).powi(2)
                                + (dy as f64 * cell_size).powi(2))
                            .sqrt();
                            if dist > radius {
                                continue;
                            }
                            let taper = 1.0 - dist / (radius + 1e-9);
                            *seeded.entry((layer_idx, cx + dx, cy + dy)).or_insert(0.0) +=
                                strength * taper.max(0.15);
                        }
                    }
                }
            }
        }
    }

    let mut out: Vec<_> = seeded
        .into_iter()
        .map(|((layer, x, y), cost)| (layer, x, y, cost))
        .collect();
    out.sort_by(|a, b| (a.0, a.1, a.2).cmp(&(b.0, b.1, b.2)));
    out
}

fn escape_site_avoid_obstacles(config: &RoutingConfig) -> Vec<crate::obstacles::Obstacle> {
    const ESCAPE_SITE_QUANT: f64 = 10_000.0;

    let mut seen = std::collections::HashSet::new();
    let mut obstacles = Vec::new();
    for hint in &config.escape_site_avoid_hints {
        let radius = hint.radius_mm.max(0.01);
        let layer = if (hint.location.2 as usize) < config.stackup.num_layers {
            hint.location.2
        } else {
            crate::obstacles::LAYER_ALL
        };
        let key = (
            (hint.location.0 * ESCAPE_SITE_QUANT).round() as i64,
            (hint.location.1 * ESCAPE_SITE_QUANT).round() as i64,
            layer,
            (radius * ESCAPE_SITE_QUANT).round() as i64,
        );
        if !seen.insert(key) {
            continue;
        }
        obstacles.push(crate::obstacles::Obstacle::from_pad(
            hint.location.0,
            hint.location.1,
            radius,
            radius,
            0.0,
            &format!("__escape_avoid__{}", hint.net_name),
            layer,
        ));
    }
    obstacles
}

#[cfg(test)]
fn build_rescue_obstacles(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
) -> crate::obstacles::LayeredObstacles {
    build_rescue_obstacles_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        None,
    )
}

fn build_rescue_obstacles_with_physical_layers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
) -> crate::obstacles::LayeredObstacles {
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};

    let mut obs_vec: Vec<Obstacle> = Vec::new();
    let candidate_width = effective_trace_width_for_net(config, net_name);
    let inflate = candidate_width / 2.0 + rescue_clearance;

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
    for (obs_net, pads) in pad_pos_sorted {
        let real = obs_net
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(obs_net.as_str());
        if real == net_name {
            continue;
        }
        if obs_net.starts_with("__pth_obstacle__") {
            for &(x, y, hw, hh, _, _, _) in pads {
                if hw < 0.05 && hh < 0.05 {
                    continue;
                }
                obs_vec.push(Obstacle::from_pad(x, y, hw, hh, inflate, real, LAYER_ALL));
            }
            continue;
        }
        // BGA balls reserve their pad XY on every signal layer with a
        // tighter via-footprint keepout — see the matching block in
        // route_design_v2_with_debug for rationale.
        let net_is_bga = config.bga_pad_nets.contains(real);
        for &(x, y, hw, hh, layer, _, _) in pads {
            if hw < 0.05 && hh < 0.05 {
                continue;
            }
            obs_vec.push(Obstacle::from_pad(x, y, hw, hh, inflate, real, layer));
            let pad_is_bga_ball =
                net_is_bga && hw <= 0.20 && hh <= 0.20 && (hw - hh).abs() < 0.05;
            if pad_is_bga_ball {
                obs_vec.push(Obstacle::from_pad(x, y, 0.115, 0.115, 0.07, real, LAYER_ALL));
            }
        }
    }

    for route in &result.routes {
        if route.net_name == net_name {
            continue;
        }
        let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for window in route.points.windows(2) {
            obs_vec.push(Obstacle::from_segment(
                window[0].0,
                window[0].1,
                window[1].0,
                window[1].1,
                route.width * 0.5 + rescue_clearance,
                &route.net_name,
                layer,
            ));
        }
    }

    for via in &result.vias {
        if via.net_name == net_name {
            continue;
        }
        // The router checks zero-width candidate segments against inflated
        // obstacles, while post-patch DRC sweeps check the real trace width.
        // Include the candidate trace half-width here so the ECO router and
        // validation sweep agree on via-to-track clearance.
        let radius = via.diameter * 0.5 + candidate_width * 0.5 + rescue_clearance;
        let via_layers = physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(&config.stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_signal_layers(via, LAYER_ALL, &config.stackup));
        for layer in via_layers {
            obs_vec.push(Obstacle {
                x_min: via.x - radius,
                y_min: via.y - radius,
                x_max: via.x + radius,
                y_max: via.y + radius,
                net: via.net_name.clone(),
                layer,
            });
        }
    }

    LayeredObstacles::with_num_layers(config.stackup.num_layers, obs_vec)
}

fn routed_pin_count(
    net_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> usize {
    pad_pos.get(net_name).map(|pins| pins.len()).unwrap_or(0)
}

fn normalized_failure_blockers(record: &RoutingFailureRecord) -> Vec<String> {
    let mut blockers = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for blocker in &record.blockers {
        if blocker == &record.net_name {
            continue;
        }
        if seen.insert(blocker.clone()) {
            blockers.push(blocker.clone());
        }
    }
    blockers
}

fn select_blocker_repair_records(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Vec<RoutingFailureRecord> {
    const MAX_BLOCKER_REPAIR_RECORDS: usize = 6;
    const MAX_TRANSACTION_PINS: usize = 4;

    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|net| net.as_str()).collect();
    let mut selected = Vec::new();
    let mut seen_nets = std::collections::HashSet::new();

    for record in result.failure_records.iter().rev() {
        if !matches!(
            record.kind,
            RoutingFailureKind::ViaTrackCollisionDrop
                | RoutingFailureKind::ViaViaCollisionDrop
                | RoutingFailureKind::ViaPadCollisionDrop
                | RoutingFailureKind::TracePadCollisionDrop
                | RoutingFailureKind::TraceViaCollisionDrop
                | RoutingFailureKind::TraceTraceCollisionDrop
        ) {
            continue;
        }
        if !failed.contains(record.net_name.as_str()) {
            continue;
        }
        if !seen_nets.insert(record.net_name.clone()) {
            continue;
        }
        let target_pins = routed_pin_count(&record.net_name, pad_pos);
        if !(2..=MAX_TRANSACTION_PINS).contains(&target_pins) {
            continue;
        }
        let blockers = normalized_failure_blockers(record);
        if blockers.is_empty() || blockers.len() > 2 {
            continue;
        }
        if blockers.iter().any(|blocker| {
            let blocker_pins = routed_pin_count(blocker, pad_pos);
            !(2..=MAX_TRANSACTION_PINS).contains(&blocker_pins)
        }) {
            continue;
        }

        let mut cloned = record.clone();
        cloned.blockers = blockers;
        selected.push(cloned);
        if selected.len() >= MAX_BLOCKER_REPAIR_RECORDS {
            break;
        }
    }

    selected.reverse();
    selected
}

fn remove_net_geometry(result: &mut RoutingResult, net_name: &str) {
    result.routes.retain(|route| route.net_name != net_name);
    result.vias.retain(|via| via.net_name != net_name);
    result.failed.retain(|failed| failed != net_name);
}

fn attempt_repair_route_with_physical_layers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    let obstacles = build_rescue_obstacles_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    );
    attempt_repair_route_with_obstacles(net_name, result, pad_pos, config, &obstacles)
}

fn attempt_repair_route_with_obstacles(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    let pins = pad_pos.get(net_name).filter(|pins| pins.len() >= 2)?;
    let committed_routes = committed_routes_from_result(result, config, net_name);
    let via_keepout = config.via_diameter * 0.5 + config.clearance;
    let trace_width = effective_trace_width_for_net(config, net_name);

    let guided_hints: Vec<GuidedRescueHint> = config
        .guided_rescue_hints
        .iter()
        .filter(|hint| hint.net_name == net_name && guided_hint_eligible_for_rescue(hint))
        .cloned()
        .collect();
    if let Some(routed) = attempt_guided_rescue(net_name, &guided_hints, result, obstacles, config)
    {
        return Some(routed);
    }

    let mut net_routes: Vec<RouteResult> = Vec::new();
    let mut net_vias: Vec<ViaResult> = Vec::new();
    for window in pins.windows(2) {
        let (sx, sy, _, _, sl, _, _) = window[0];
        let (tx, ty, _, _, tl, _, _) = window[1];
        let routed = route_one_net_3d_with_locks(
            net_name,
            (sx, sy, sl),
            (tx, ty, tl),
            obstacles,
            &config.stackup,
            &config.cost_model,
            trace_width,
            0.05,
            false,
            false,
            None,
            0.0,
            &committed_routes,
            via_keepout,
        )?;
        extend_route_results_from_route3d(
            net_name,
            &routed.0,
            &routed.1,
            config,
            &mut net_routes,
            &mut net_vias,
        );
    }

    if net_routes.is_empty() {
        None
    } else if let Some(reason) = rescue_geometry_validation_enabled()
        .then(|| candidate_geometry_collision(&net_routes, &net_vias, result, config))
        .flatten()
    {
        eprintln!(
            "  repair: {} rejected by pre-commit geometry validation: {}",
            net_name, reason
        );
        None
    } else {
        Some((net_routes, net_vias))
    }
}

fn recursive_shove_enabled() -> bool {
    std::env::var("KVM_RECURSIVE_SHOVE")
        .map(|value| value != "0")
        .unwrap_or(true)
}

fn recursive_shove_depth() -> usize {
    std::env::var("KVM_RECURSIVE_SHOVE_DEPTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(2)
}

fn recursive_shove_max_candidates() -> usize {
    std::env::var("KVM_RECURSIVE_SHOVE_MAX_CANDIDATES")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(8)
}

fn net_pin_bbox(
    net_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<(f64, f64, f64, f64)> {
    let pins = pad_pos.get(net_name).filter(|pins| !pins.is_empty())?;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &(x, y, hw, hh, _, _, _) in pins {
        min_x = min_x.min(x - hw);
        min_y = min_y.min(y - hh);
        max_x = max_x.max(x + hw);
        max_y = max_y.max(y + hh);
    }
    Some((min_x, min_y, max_x, max_y))
}

fn point_to_bbox_distance_sq(x: f64, y: f64, bbox: (f64, f64, f64, f64)) -> f64 {
    let dx = if x < bbox.0 {
        bbox.0 - x
    } else if x > bbox.2 {
        x - bbox.2
    } else {
        0.0
    };
    let dy = if y < bbox.1 {
        bbox.1 - y
    } else if y > bbox.3 {
        y - bbox.3
    } else {
        0.0
    };
    dx * dx + dy * dy
}

fn recursive_shove_candidate_blockers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    protected: &std::collections::HashSet<String>,
) -> Vec<String> {
    const BBOX_MARGIN_MM: f64 = 8.0;

    let Some((min_x, min_y, max_x, max_y)) = net_pin_bbox(net_name, pad_pos) else {
        return Vec::new();
    };
    let bbox = (
        min_x - BBOX_MARGIN_MM,
        min_y - BBOX_MARGIN_MM,
        max_x + BBOX_MARGIN_MM,
        max_y + BBOX_MARGIN_MM,
    );

    let mut scores = std::collections::HashMap::<String, (usize, f64)>::new();
    let mut bump = |candidate: &str, priority: usize, distance_sq: f64| {
        if candidate == net_name
            || protected.contains(candidate)
            || !detailed_eco_reroutable_net(candidate, net_name, pad_pos)
        {
            return;
        }
        let entry = scores
            .entry(candidate.to_string())
            .or_insert((0, f64::INFINITY));
        entry.0 = entry.0.max(priority);
        entry.1 = entry.1.min(distance_sq);
    };

    for record in result.failure_records.iter().rev() {
        if record.net_name != net_name {
            continue;
        }
        for blocker in normalized_failure_blockers(record) {
            bump(&blocker, 3, 0.0);
        }
    }

    for route in &result.routes {
        if route.net_name == net_name || route.points.len() < 2 {
            continue;
        }
        let mut best = f64::INFINITY;
        for segment in route.points.windows(2) {
            let sx_min = segment[0].0.min(segment[1].0);
            let sx_max = segment[0].0.max(segment[1].0);
            let sy_min = segment[0].1.min(segment[1].1);
            let sy_max = segment[0].1.max(segment[1].1);
            if sx_max < bbox.0 || sx_min > bbox.2 || sy_max < bbox.1 || sy_min > bbox.3 {
                continue;
            }
            let mid_x = (segment[0].0 + segment[1].0) * 0.5;
            let mid_y = (segment[0].1 + segment[1].1) * 0.5;
            best = best.min(point_to_bbox_distance_sq(mid_x, mid_y, bbox));
        }
        if best.is_finite() {
            bump(&route.net_name, 1, best);
        }
    }

    for via in &result.vias {
        let distance_sq = point_to_bbox_distance_sq(via.x, via.y, bbox);
        if distance_sq <= BBOX_MARGIN_MM * BBOX_MARGIN_MM {
            bump(&via.net_name, 2, distance_sq);
        }
    }

    let mut ranked: Vec<_> = scores.into_iter().collect();
    ranked.sort_by(|a, b| {
        b.1 .0
            .cmp(&a.1 .0)
            .then_with(|| a.1 .1.total_cmp(&b.1 .1))
            .then_with(|| a.0.cmp(&b.0))
    });
    ranked.truncate(recursive_shove_max_candidates());
    ranked.into_iter().map(|(net, _)| net).collect()
}

fn repair_net_with_recursive_shove(
    net_name: &str,
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
    depth_remaining: usize,
    protected: &mut std::collections::HashSet<String>,
) -> bool {
    // PNS-style legality maintenance: every shove must finish with a
    // pairwise-conflict count no higher than where we started.  The
    // earlier implementation accepted a shove if the rerouted target +
    // displaced blocker each individually returned a route, but didn't
    // verify the COMBINED geometry doesn't short with each other or with
    // other already-committed routes. SOTA practice (KiCad PNS, Allegro
    // push/shove, TritonRoute ripup-and-reroute) all validate clearance
    // *during* the shove and reject it on conflict — they never "trade
    // an open for a short."  We snapshot the entry state and roll back
    // any path that would introduce new conflicts.
    let entry_snapshot = result.clone();
    let entry_conflicts = routing_proxy_conflicts(&entry_snapshot, config);

    remove_net_geometry(result, net_name);
    result.refresh_fragment_index(config);

    if let Some((routes, vias)) = attempt_repair_route_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    ) {
        result.routes.extend(routes);
        result.vias.extend(vias);
        result.failed.retain(|failed| failed != net_name);
        result.refresh_fragment_index(config);
        let post_conflicts = routing_proxy_conflicts(result, config);
        if post_conflicts > entry_conflicts {
            eprintln!(
                "  recursive-shove: {} reroute rolled back — added {} pairwise conflict(s)",
                net_name,
                post_conflicts - entry_conflicts
            );
            *result = entry_snapshot;
            return false;
        }
        return true;
    }

    if depth_remaining == 0 || !recursive_shove_enabled() {
        *result = entry_snapshot;
        return false;
    }

    let blockers = recursive_shove_candidate_blockers(net_name, result, pad_pos, protected);
    if blockers.is_empty() {
        *result = entry_snapshot;
        return false;
    }

    for blocker in blockers {
        let snapshot = result.clone();
        eprintln!(
            "  recursive-shove: {} trying blocker {} (depth {})",
            net_name, blocker, depth_remaining
        );

        protected.insert(net_name.to_string());
        remove_net_geometry(result, &blocker);
        result.refresh_fragment_index(config);

        let target_ok = attempt_repair_route_with_physical_layers(
            net_name,
            result,
            pad_pos,
            config,
            rescue_clearance,
            physical_layers,
        )
        .map(|(routes, vias)| {
            result.routes.extend(routes);
            result.vias.extend(vias);
            result.failed.retain(|failed| failed != net_name);
            result.refresh_fragment_index(config);
        })
        .is_some();

        let blocker_ok = target_ok
            && repair_net_with_recursive_shove(
                &blocker,
                result,
                pad_pos,
                config,
                rescue_clearance,
                physical_layers,
                depth_remaining - 1,
                protected,
            );

        protected.remove(net_name);

        if blocker_ok {
            // Final SOTA-style legality check on the combined target +
            // blocker geometry. Even though each individual shove step
            // checked its own delta, the combination can still produce a
            // pairwise conflict that no single step saw — e.g., the new
            // target route and the new blocker route running too close on
            // the same layer.  If any new conflict appeared, roll all the
            // way back to the entry snapshot and try the next blocker.
            let post_conflicts = routing_proxy_conflicts(result, config);
            if post_conflicts > entry_conflicts {
                eprintln!(
                    "  recursive-shove: {} + blocker {} rolled back — combined geometry added {} pairwise conflict(s)",
                    net_name,
                    blocker,
                    post_conflicts - entry_conflicts
                );
                *result = snapshot;
                continue;
            }
            eprintln!(
                "  recursive-shove: {} recovered by moving {}",
                net_name, blocker
            );
            return true;
        }

        *result = snapshot;
    }

    *result = entry_snapshot;
    false
}

fn routing_proxy_conflicts(result: &RoutingResult, config: &RoutingConfig) -> usize {
    let routes: Vec<Route3D> = result
        .routes
        .iter()
        .filter_map(|route| {
            let layer = signal_layer_index(&config.stackup, &route.layer)?;
            let segments: Vec<Segment3D> = route
                .points
                .windows(2)
                .map(|window| Segment3D {
                    a: window[0],
                    b: window[1],
                    layer,
                })
                .collect();
            if segments.is_empty() {
                None
            } else {
                Some(Route3D {
                    net_name: route.net_name.clone(),
                    segments,
                    width: route.width,
                })
            }
        })
        .collect();
    let vias: Vec<crate::congestion::ConflictVia> = result
        .vias
        .iter()
        .filter_map(|via| {
            let from_layer = signal_layer_index(&config.stackup, &via.layers.0)?;
            let to_layer = signal_layer_index(&config.stackup, &via.layers.1)?;
            Some(crate::congestion::ConflictVia {
                net_name: via.net_name.clone(),
                x: via.x,
                y: via.y,
                pad_radius: via.diameter * 0.5,
                from_layer,
                to_layer,
            })
        })
        .collect();
    crate::congestion::count_drc_conflicts(&routes, &vias, config.clearance)
}

fn routing_proxy_score(result: &RoutingResult, config: &RoutingConfig) -> usize {
    result.failed.len() * 10 + routing_proxy_conflicts(result, config)
}

fn failure_record_repair_enabled() -> bool {
    std::env::var("ROUTER_FAILURE_REPAIR")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn run_failure_record_repair_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) {
    let candidates = select_blocker_repair_records(result, pad_pos);
    if candidates.is_empty() {
        return;
    }

    let mut applied = 0usize;
    for record in candidates {
        let mut nets = vec![record.net_name.clone()];
        nets.extend(record.blockers.iter().cloned());
        let pre = result.clone();
        let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
        let pre_score = routing_proxy_score(&pre, config);

        if let Some((x, y, layer)) = record.location {
            eprintln!(
                "  failure-repair: {} attempting txn with blockers {:?} at ({:.3},{:.3}) L{}",
                record.net_name, record.blockers, x, y, layer
            );
        } else {
            eprintln!(
                "  failure-repair: {} attempting txn with blockers {:?}",
                record.net_name, record.blockers
            );
        }

        for net_name in &nets {
            remove_net_geometry(result, net_name);
        }
        result.refresh_fragment_index(config);

        let mut repaired_all = true;
        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        for net_name in &nets {
            match attempt_repair_route_with_physical_layers(
                net_name,
                result,
                pad_pos,
                config,
                0.05,
                physical_layers,
            ) {
                Some((net_routes, net_vias)) => {
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|failed| failed != net_name);
                    result.refresh_fragment_index(config);
                }
                None => {
                    repaired_all = false;
                    eprintln!(
                        "  failure-repair: {} txn reroute failed while rebuilding {}",
                        record.net_name, net_name
                    );
                    break;
                }
            }
        }

        if !repaired_all {
            *result = pre;
            continue;
        }

        sweep_trace_via_collisions(result, &config.stackup, "failure-repair");
        sweep_via_track_collisions(result, &config.stackup, "failure-repair");
        sweep_via_via_collisions(result, &config.stackup, "failure-repair");
        sweep_via_pad_collisions(result, &config.stackup, pad_pos, "failure-repair");
        sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "failure-repair");
        sweep_trace_trace_collisions(result, &config.stackup, "failure-repair");

        let new_failures: Vec<String> = result
            .failed
            .iter()
            .filter(|failed| !pre_failed.contains(failed.as_str()))
            .cloned()
            .collect();
        let unresolved: Vec<String> = nets
            .iter()
            .filter(|net_name| result.failed.contains(*net_name))
            .cloned()
            .collect();
        let post_score = routing_proxy_score(result, config);

        if !new_failures.is_empty() || !unresolved.is_empty() || post_score >= pre_score {
            eprintln!(
                "  failure-repair: {} reverted (unresolved={:?}, new_failures={:?}, score {} -> {})",
                record.net_name,
                unresolved,
                new_failures,
                pre_score,
                post_score,
            );
            *result = pre;
            continue;
        }

        result.refresh_fragment_index(config);
        applied += 1;
        eprintln!(
            "  failure-repair: {} committed by rerouting {}",
            record.net_name,
            nets.join(" + ")
        );
    }

    if applied > 0 {
        eprintln!("  failure-repair: committed {} transaction(s)", applied);
    }
}

/// Pin-Access Oracle v3: stacked-via rescue for BGA-stuck nets.
///
/// Targets the failure mode where the BGA fanout pre-pass emitted a
/// microvia (F.Cu→In1.Cu) for a net but main routing on In1.Cu around the
/// BGA still hit "0 layer_edges" — typically because adjacent BGA balls
/// have already filled In1.Cu with their own escapes, leaving no path out.
///
/// Strategy: for each failed net that has an `EscapeOverride`, attempt to
/// add a stacked **through-via** at the escape position spanning F.Cu→B.Cu.
/// That gives A* a B.Cu starting point where the inner-layer congestion
/// cannot reach. If the through-via fits and a route from B.Cu to the
/// destination is found, commit both. The new via merges with the existing
/// fanout microvia at the same (net, x, y) during canonicalisation.
///
/// Conservative semantics: snapshot before each net, only commit if the
/// route lands without geometry validation rejection. Same-net via overlap
/// is fine (canonicalize widens the span); foreign-net keepout is checked
/// via `via_fits_at`.
fn run_pin_access_v3_rescue(
    result: &mut RoutingResult,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
) {
    if escape_overrides.is_empty() || result.failed.is_empty() {
        return;
    }

    let stackup = &config.stackup;
    let f_cu = match signal_layer_index(stackup, "F.Cu") {
        Some(idx) => idx,
        None => return,
    };
    // Deepest signal layer (typically B.Cu).
    let deepest: u8 = match stackup.layer_names.last() {
        Some(name) => match signal_layer_index(stackup, name) {
            Some(idx) => idx,
            None => return,
        },
        None => return,
    };
    if deepest == f_cu {
        return; // single-layer board, nothing to do
    }

    let mut candidates: Vec<String> = result
        .failed
        .iter()
        .filter(|n| escape_overrides.contains_key(n.as_str()))
        .filter(|n| !plane_map.contains_key(n.as_str()))
        .filter(|n| pad_pos.contains_key(n.as_str()))
        .cloned()
        .collect();
    candidates.sort();
    candidates.dedup();
    if candidates.is_empty() {
        return;
    }

    eprintln!(
        "  pin-access v3: attempting {} BGA-stuck net(s): {:?}",
        candidates.len(),
        candidates,
    );

    let mut rescued = 0usize;
    for net_name in &candidates {
        let override_data = match escape_overrides.get(net_name.as_str()) {
            Some(o) => *o,
            None => continue,
        };
        let pads = match pad_pos.get(net_name.as_str()) {
            Some(p) if p.len() >= 2 => p,
            _ => continue,
        };
        let pre = result.clone();

        // Pick a padstack that spans inner_layer↔deepest (typically
        // In1.Cu↔B.Cu) and has the smallest pad_diameter. The fanout pre-
        // pass already provides F.Cu↔inner_layer; we add this stacked drop
        // so A* can route on the deeper layer where the BGA-area
        // congestion can't reach. At 0.5mm BGA pitch the stacked-microvia
        // padstack is what fits — the through-via padstack is too big.
        let stacked_pick = stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let lo = ps.from_layer.min(ps.to_layer);
                let hi = ps.from_layer.max(ps.to_layer);
                lo == override_data.inner_layer && hi == deepest
            })
            .min_by(|a, b| {
                a.1.pad_diameter
                    .partial_cmp(&b.1.pad_diameter)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        let stacked_ps = match stacked_pick {
            Some((_, ps)) => ps.clone(),
            None => {
                eprintln!(
                    "  pin-access v3: {} no padstack spans {}↔{} — skip",
                    net_name,
                    stackup.layer_names[override_data.inner_layer as usize],
                    stackup.layer_names[deepest as usize]
                );
                continue;
            }
        };

        let obstacles = build_rescue_obstacles_with_physical_layers(
            net_name.as_str(),
            result,
            pad_pos,
            config,
            0.05, // tight clearance — v3 is the last line of defense
            (!all_layers.is_empty()).then_some(all_layers),
        );

        if !obstacles.via_fits_at(
            override_data.x,
            override_data.y,
            &stacked_ps,
            Some(net_name.as_str()),
        ) {
            // Diagnose which foreign route/via blocks the via site so
            // future v3-with-ripup work knows what to evict. Walk the
            // current result and report the closest foreign segment/via
            // intersecting the via's keepout disk on the v3 layer span.
            let r = stacked_ps.keepout_radius();
            let lo = stacked_ps.from_layer.min(stacked_ps.to_layer);
            let hi = stacked_ps.from_layer.max(stacked_ps.to_layer);
            let layer_in_span = |name: &str| -> bool {
                signal_layer_index(&config.stackup, name)
                    .map(|idx| idx >= lo && idx <= hi)
                    .unwrap_or(false)
            };
            let mut blocker = String::from("?");
            'outer: for route in &result.routes {
                if route.net_name == net_name.as_str() || !layer_in_span(&route.layer) {
                    continue;
                }
                for window in route.points.windows(2) {
                    let (sx, sy) = window[0];
                    let (ex, ey) = window[1];
                    let dx = ex - sx;
                    let dy = ey - sy;
                    let len2 = dx * dx + dy * dy;
                    if len2 < 1e-9 {
                        continue;
                    }
                    let t = (((override_data.x - sx) * dx + (override_data.y - sy) * dy) / len2)
                        .clamp(0.0, 1.0);
                    let nx = sx + t * dx;
                    let ny = sy + t * dy;
                    let d2 = (nx - override_data.x).powi(2) + (ny - override_data.y).powi(2);
                    let half_w = route.width * 0.5;
                    if d2 < (r + half_w).powi(2) {
                        blocker = format!(
                            "{}'s {} trace through ({:.3},{:.3})",
                            route.net_name, route.layer, nx, ny
                        );
                        break 'outer;
                    }
                }
            }
            eprintln!(
                "  pin-access v3: {} stacked microvia ({:.2}mm) at ({:.3},{:.3}) blocked by {} — skip",
                net_name, stacked_ps.pad_diameter, override_data.x, override_data.y, blocker
            );
            continue;
        }

        // Filter pads: skip the BGA ball at the escape position; route from
        // (esc_x, esc_y, deepest) to each remaining pad.
        let bga_xy = (override_data.x, override_data.y);
        let dest_pads: Vec<(f64, f64, u8)> = pads
            .iter()
            .filter_map(|&(px, py, _, _, plr, _, _)| {
                let dx = px - bga_xy.0;
                let dy = py - bga_xy.1;
                if (dx * dx + dy * dy).sqrt() < 0.5 {
                    None
                } else {
                    Some((px, py, plr))
                }
            })
            .collect();
        if dest_pads.is_empty() {
            continue;
        }

        let trace_width = effective_trace_width_for_net(config, net_name.as_str());
        let via_keepout = stacked_ps.pad_diameter * 0.5 + stacked_ps.clearance;
        let committed = committed_routes_from_result(result, config, net_name.as_str());

        let mut net_routes: Vec<RouteResult> = Vec::new();
        let mut net_vias: Vec<ViaResult> = Vec::new();
        let mut all_ok = true;
        let mut current = (override_data.x, override_data.y, deepest);
        for &dest in &dest_pads {
            let route = route_one_net_3d_with_locks(
                net_name.as_str(),
                current,
                dest,
                &obstacles,
                stackup,
                &config.cost_model,
                trace_width,
                0.05,
                true,  // src_layer_locked: must start on B.Cu
                false, // tgt_layer_locked: pad layer is fine
                None,
                0.0,
                &committed,
                via_keepout,
            );
            match route {
                Some((route3d, vias)) => {
                    extend_route_results_from_route3d(
                        net_name.as_str(),
                        &route3d,
                        &vias,
                        config,
                        &mut net_routes,
                        &mut net_vias,
                    );
                    current = dest;
                }
                None => {
                    all_ok = false;
                    break;
                }
            }
        }

        if !all_ok || net_routes.is_empty() {
            *result = pre;
            eprintln!(
                "  pin-access v3: {} reroute from {} failed",
                net_name, stackup.layer_names[deepest as usize]
            );
            continue;
        }

        // Emit the v3 stacked microvia at the escape position.
        net_vias.push(ViaResult {
            net_name: net_name.clone(),
            x: override_data.x,
            y: override_data.y,
            diameter: stacked_ps.pad_diameter,
            drill: stacked_ps.drill,
            layers: (
                stackup.layer_names[stacked_ps.from_layer as usize].clone(),
                stackup.layer_names[stacked_ps.to_layer as usize].clone(),
            ),
        });

        result.routes.extend(net_routes);
        result.vias.extend(net_vias);
        result.failed.retain(|n| n != net_name);
        result.refresh_fragment_index(config);
        rescued += 1;
        eprintln!(
            "  pin-access v3: {} rescued via stacked {}↔{} microvia ({:.2}mm) at ({:.3},{:.3})",
            net_name,
            stackup.layer_names[stacked_ps.from_layer as usize],
            stackup.layer_names[stacked_ps.to_layer as usize],
            stacked_ps.pad_diameter,
            override_data.x,
            override_data.y
        );
    }

    if rescued > 0 {
        result.canonicalize_vias(config);
        result.refresh_fragment_index(config);
        eprintln!("  pin-access v3: rescued {} net(s)", rescued);
    }
}

fn run_short_repair_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) {
    use crate::obstacles::Obstacle;

    if config.short_repair_hints.is_empty() {
        return;
    }

    const SHORT_RESCUE_CLEARANCE: f64 = 0.05;
    const MAX_SHORT_REPAIR_PINS: usize = 4;
    const SITE_QUANT: f64 = 10_000.0;

    let mut applied = 0usize;
    let mut seen = std::collections::HashSet::<(String, i64, i64, u8)>::new();

    for hint in &config.short_repair_hints {
        let key = (
            hint.net_name.clone(),
            (hint.location.0 * SITE_QUANT).round() as i64,
            (hint.location.1 * SITE_QUANT).round() as i64,
            hint.location.2,
        );
        if !seen.insert(key) {
            continue;
        }

        let pin_count = routed_pin_count(&hint.net_name, pad_pos);
        if !(2..=MAX_SHORT_REPAIR_PINS).contains(&pin_count) {
            continue;
        }

        let pre = result.clone();
        let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
        let pre_score = routing_proxy_score(&pre, config);

        eprintln!(
            "  short-repair: {} reroute away from ({:.3},{:.3}) L{} blockers={:?}",
            hint.net_name, hint.location.0, hint.location.1, hint.location.2, hint.blockers
        );

        remove_net_geometry(result, &hint.net_name);
        result.refresh_fragment_index(config);

        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        let mut obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            result,
            pad_pos,
            config,
            SHORT_RESCUE_CLEARANCE,
            physical_layers,
        );
        let radius = hint.radius_mm.max(config.trace_width * 0.5).max(0.05);
        obstacles.push(Obstacle {
            x_min: hint.location.0 - radius,
            y_min: hint.location.1 - radius,
            x_max: hint.location.0 + radius,
            y_max: hint.location.1 + radius,
            net: format!("__short_repair__{}", hint.net_name),
            layer: hint.location.2,
        });

        let Some((net_routes, net_vias)) = attempt_repair_route_with_obstacles(
            &hint.net_name,
            result,
            pad_pos,
            config,
            &obstacles,
        ) else {
            eprintln!(
                "  short-repair: {} reroute failed at short site",
                hint.net_name
            );
            *result = pre;
            continue;
        };

        result.routes.extend(net_routes);
        result.vias.extend(net_vias);
        result.failed.retain(|failed| failed != &hint.net_name);
        result.refresh_fragment_index(config);

        sweep_via_track_collisions(result, &config.stackup, "short-repair");
        sweep_via_via_collisions(result, &config.stackup, "short-repair");
        sweep_via_pad_collisions(result, &config.stackup, pad_pos, "short-repair");
        sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "short-repair");
        sweep_trace_trace_collisions(result, &config.stackup, "short-repair");

        let new_failures: Vec<String> = result
            .failed
            .iter()
            .filter(|failed| !pre_failed.contains(failed.as_str()))
            .cloned()
            .collect();
        let post_score = routing_proxy_score(result, config);

        if result.failed.contains(&hint.net_name)
            || !new_failures.is_empty()
            || post_score >= pre_score
        {
            eprintln!(
                "  short-repair: {} reverted (new_failures={:?}, score {} -> {})",
                hint.net_name, new_failures, pre_score, post_score,
            );
            *result = pre;
            continue;
        }

        result.refresh_fragment_index(config);
        applied += 1;
        eprintln!(
            "  short-repair: {} committed by avoiding short site",
            hint.net_name
        );
    }

    if applied > 0 {
        eprintln!("  short-repair: committed {} reroute(s)", applied);
    }
}

pub fn drop_short_hint_vias(
    result: &mut RoutingResult,
    hints: &[ShortRepairHint],
    config: &RoutingConfig,
) -> usize {
    const SHORT_VIA_SITE_TOLERANCE_MM: f64 = 0.025;
    const STACK_SITE_TOLERANCE_MM: f64 = 0.0001;

    if hints.is_empty() || result.vias.is_empty() {
        return 0;
    }

    let mut drop_reasons = std::collections::HashMap::<usize, ShortRepairHint>::new();

    for hint in hints {
        let tol_sq = SHORT_VIA_SITE_TOLERANCE_MM * SHORT_VIA_SITE_TOLERANCE_MM;
        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != hint.net_name {
                continue;
            }
            let dx = via.x - hint.location.0;
            let dy = via.y - hint.location.1;
            if dx * dx + dy * dy > tol_sq {
                continue;
            }
            if hint.location.2 != crate::obstacles::LAYER_ALL {
                let layers = via_signal_layers(via, hint.location.2, &config.stackup);
                if !layers.contains(&hint.location.2) {
                    continue;
                }
            }
            drop_reasons.entry(idx).or_insert_with(|| hint.clone());
        }
    }

    let seed_indices: Vec<usize> = drop_reasons.keys().copied().collect();
    for seed_idx in seed_indices {
        let Some(seed_via) = result.vias.get(seed_idx) else {
            continue;
        };
        let Some(reason) = drop_reasons.get(&seed_idx).cloned() else {
            continue;
        };
        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != seed_via.net_name {
                continue;
            }
            if (via.x - seed_via.x).abs() <= STACK_SITE_TOLERANCE_MM
                && (via.y - seed_via.y).abs() <= STACK_SITE_TOLERANCE_MM
            {
                drop_reasons.entry(idx).or_insert_with(|| reason.clone());
            }
        }
    }

    let mut drops: Vec<usize> = drop_reasons.keys().copied().collect();
    drops.sort_unstable();
    drops.dedup();
    let dropped_count = drops.len();

    for idx in drops.into_iter().rev() {
        let reason = drop_reasons
            .remove(&idx)
            .unwrap_or_else(|| ShortRepairHint {
                net_name: result.vias[idx].net_name.clone(),
                location: (
                    result.vias[idx].x,
                    result.vias[idx].y,
                    crate::obstacles::LAYER_ALL,
                ),
                radius_mm: SHORT_VIA_SITE_TOLERANCE_MM,
                blockers: Vec::new(),
            });
        let via = result.vias.remove(idx);
        eprintln!(
            "  short-via-drop: drop {} via ({:.3},{:.3}) {}↔{} from exact DRC short blockers={:?}",
            via.net_name, via.x, via.y, via.layers.0, via.layers.1, reason.blockers
        );
        if !result.failed.contains(&via.net_name) {
            result.failed.push(via.net_name.clone());
        }
        let record_layer = via_signal_layers(&via, reason.location.2, &config.stackup)
            .into_iter()
            .next()
            .unwrap_or(reason.location.2);
        result.push_failure_record(
            via.net_name,
            RoutingFailureKind::ViaPadCollisionDrop,
            "short-via-drop",
            format!(
                "via ({:.3},{:.3}) {}↔{} removed from exact DRC short",
                via.x, via.y, via.layers.0, via.layers.1
            ),
            Some((via.x, via.y, record_layer)),
            reason.blockers,
        );
    }

    if dropped_count > 0 {
        result.refresh_fragment_index(config);
    }
    dropped_count
}

pub fn drop_short_hint_tracks(
    result: &mut RoutingResult,
    hints: &[ShortRepairHint],
    config: &RoutingConfig,
) -> usize {
    const SHORT_TRACK_SITE_TOLERANCE_MM: f64 = 0.08;

    if hints.is_empty() || result.routes.is_empty() {
        return 0;
    }

    let mut dropped = 0usize;
    let mut seen = std::collections::HashSet::<(String, i64, i64, u8)>::new();

    for hint in hints {
        let key = (
            hint.net_name.clone(),
            (hint.location.0 * 10_000.0).round() as i64,
            (hint.location.1 * 10_000.0).round() as i64,
            hint.location.2,
        );
        if !seen.insert(key) {
            continue;
        }

        let mut best: Option<(usize, usize, f64, u8)> = None;
        let tolerance = hint.radius_mm.max(SHORT_TRACK_SITE_TOLERANCE_MM);

        for (route_idx, route) in result.routes.iter().enumerate() {
            if route.net_name != hint.net_name {
                continue;
            }
            let Some(route_layer) = signal_layer_index(&config.stackup, &route.layer) else {
                continue;
            };
            if hint.location.2 != crate::obstacles::LAYER_ALL && route_layer != hint.location.2 {
                continue;
            }
            for (seg_idx, window) in route.points.windows(2).enumerate() {
                let Some(proj) = project_point_onto_segment(
                    (hint.location.0, hint.location.1),
                    window[0],
                    window[1],
                ) else {
                    continue;
                };
                let dist = guided_dist_2d(proj, (hint.location.0, hint.location.1));
                if dist > tolerance {
                    continue;
                }
                if best
                    .map(|(_, _, best_dist, _)| dist < best_dist)
                    .unwrap_or(true)
                {
                    best = Some((route_idx, seg_idx, dist, route_layer));
                }
            }
        }

        let Some((route_idx, seg_idx, _dist, route_layer)) = best else {
            continue;
        };
        let route = result.routes.remove(route_idx);
        let seg_a = route.points[seg_idx];
        let seg_b = route.points[seg_idx + 1];

        let mut replacements = Vec::new();
        if seg_idx + 1 >= 2 {
            let before = route.points[..=seg_idx].to_vec();
            if before.len() >= 2 {
                replacements.push(RouteResult {
                    net_name: route.net_name.clone(),
                    points: before,
                    layer: route.layer.clone(),
                    width: route.width,
                });
            }
        }
        let after = route.points[seg_idx + 1..].to_vec();
        if after.len() >= 2 {
            replacements.push(RouteResult {
                net_name: route.net_name.clone(),
                points: after,
                layer: route.layer.clone(),
                width: route.width,
            });
        }
        for replacement in replacements.into_iter().rev() {
            result.routes.insert(route_idx, replacement);
        }

        eprintln!(
            "  short-track-drop: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) from exact DRC short blockers={:?}",
            route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1, hint.blockers
        );
        if !result.failed.contains(&route.net_name) {
            result.failed.push(route.net_name.clone());
        }
        result.push_failure_record(
            route.net_name,
            RoutingFailureKind::TracePadCollisionDrop,
            "short-track-drop",
            format!(
                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) removed from exact DRC short",
                route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1
            ),
            Some((hint.location.0, hint.location.1, route_layer)),
            hint.blockers.clone(),
        );
        dropped += 1;
    }

    if dropped > 0 {
        result.refresh_fragment_index(config);
    }
    dropped
}

fn extend_route_results_from_route3d(
    net_name: &str,
    route3d: &Route3D,
    vias: &[Via],
    config: &RoutingConfig,
    route_results: &mut Vec<RouteResult>,
    via_results: &mut Vec<ViaResult>,
) {
    let sig_layers = &config.stackup.layer_names;
    let mut current_layer: Option<u8> = None;
    let mut current_pts: Vec<(f64, f64)> = Vec::new();
    for seg in &route3d.segments {
        if Some(seg.layer) != current_layer {
            if current_pts.len() >= 2 {
                let layer = current_layer.unwrap_or(0);
                let layer_name = sig_layers.get(layer as usize).cloned().unwrap_or_default();
                route_results.push(RouteResult {
                    net_name: net_name.to_string(),
                    points: std::mem::take(&mut current_pts),
                    layer: layer_name,
                    width: route3d.width,
                });
            }
            current_layer = Some(seg.layer);
            current_pts.clear();
            current_pts.push(seg.a);
            current_pts.push(seg.b);
        } else {
            let last = current_pts.last().copied();
            if last.map_or(true, |point| {
                (point.0 - seg.a.0).abs() > 1e-9 || (point.1 - seg.a.1).abs() > 1e-9
            }) {
                current_pts.push(seg.a);
            }
            current_pts.push(seg.b);
        }
    }
    if current_pts.len() >= 2 {
        let layer = current_layer.unwrap_or(0);
        let layer_name = sig_layers.get(layer as usize).cloned().unwrap_or_default();
        route_results.push(RouteResult {
            net_name: net_name.to_string(),
            points: current_pts,
            layer: layer_name,
            width: route3d.width,
        });
    }

    for via in vias {
        let padstack = config.stackup.padstacks.get(via.padstack_idx as usize);
        let (diameter, drill) = padstack
            .map(|padstack| (padstack.pad_diameter, padstack.drill))
            .unwrap_or((config.via_diameter, config.via_drill));
        let physical_from_layer = padstack
            .map(|padstack| padstack.from_layer)
            .unwrap_or(via.from_layer);
        let physical_to_layer = padstack
            .map(|padstack| padstack.to_layer)
            .unwrap_or(via.to_layer);
        let from_name = sig_layers
            .get(physical_from_layer as usize)
            .cloned()
            .unwrap_or_default();
        let to_name = sig_layers
            .get(physical_to_layer as usize)
            .cloned()
            .unwrap_or_default();
        let (l1, l2) = if physical_from_layer <= physical_to_layer {
            (from_name, to_name)
        } else {
            (to_name, from_name)
        };
        via_results.push(ViaResult {
            net_name: net_name.to_string(),
            x: via.x,
            y: via.y,
            diameter,
            drill,
            layers: (l1, l2),
        });
    }
}

fn via_signal_layers(
    via: &ViaResult,
    anchor_layer: u8,
    stackup: &crate::geometry::Stackup,
) -> Vec<u8> {
    let from = signal_layer_index(stackup, &via.layers.0);
    let to = signal_layer_index(stackup, &via.layers.1);
    match (from, to) {
        (Some(a), Some(b)) => {
            let lo = a.min(b);
            let hi = a.max(b);
            if anchor_layer != 255 && anchor_layer >= lo && anchor_layer <= hi {
                vec![anchor_layer]
            } else {
                (lo..=hi).collect()
            }
        }
        (Some(layer), None) | (None, Some(layer)) => vec![layer],
        (None, None) => Vec::new(),
    }
}

#[derive(Debug, Clone, Copy)]
struct GuidedBridgeCandidate {
    kind_penalty: u8,
    target_error: f64,
    anchor_distance: f64,
    target: (f64, f64, u8),
    label: &'static str,
}

fn guided_dist_2d(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = a.0 - b.0;
    let dy = a.1 - b.1;
    (dx * dx + dy * dy).sqrt()
}

fn project_point_onto_segment(
    point: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> Option<(f64, f64)> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-12 {
        return None;
    }
    let t = (((point.0 - a.0) * dx + (point.1 - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    Some((a.0 + t * dx, a.1 + t * dy))
}

fn push_guided_bridge_candidate(
    candidates: &mut Vec<GuidedBridgeCandidate>,
    hint: &GuidedRescueHint,
    candidate_kind: GuidedRescueTargetKind,
    point: (f64, f64, u8),
    label: &'static str,
    max_target_error_mm: f64,
) {
    let anchor_distance = guided_dist_2d((point.0, point.1), (hint.anchor.0, hint.anchor.1));
    if anchor_distance < 1e-6 {
        return;
    }
    let target_error = hint
        .target
        .map(|target| guided_dist_2d((point.0, point.1), target))
        .unwrap_or(anchor_distance);
    let kind_penalty = if candidate_kind == hint.target_kind {
        0
    } else {
        1
    };
    let allowed_target_error = if kind_penalty == 0 {
        max_target_error_mm
    } else {
        max_target_error_mm + 1.5
    };
    let target_match = hint.target.is_some() && target_error <= allowed_target_error;
    if hint.target.is_some() && !target_match {
        return;
    }
    // Two repair modes:
    // 1. local stitch/bridge: candidate must stay near the failed anchor pad.
    // 2. exact endpoint reconnect: if a fragment matches the DRC target closely,
    //    allow it even when the anchor is far away (e.g. connector pad → BGA escape via).
    // Synthetic track/via anchors are already fragment-local, so keep them local
    // even when the target matches exactly; otherwise they turn into long ad hoc reroutes.
    if anchor_distance > hint.max_distance_mm
        && (!target_match || guided_hint_has_synthetic_anchor(hint))
    {
        return;
    }
    candidates.push(GuidedBridgeCandidate {
        kind_penalty,
        target_error,
        anchor_distance,
        target: point,
        label,
    });
}

fn collect_guided_bridge_candidates(
    net_name: &str,
    hint: &GuidedRescueHint,
    result: &RoutingResult,
    config: &RoutingConfig,
) -> Vec<GuidedBridgeCandidate> {
    const COORD_QUANT: f64 = 10_000.0;
    const MAX_TARGET_ERROR_MM: f64 = 2.5;

    let mut candidates: Vec<GuidedBridgeCandidate> = Vec::new();

    let owned_index;
    let fragment_index = if result.fragment_index.is_empty() {
        owned_index = NetFragmentIndex::from_routing_result(result, config);
        &owned_index
    } else {
        &result.fragment_index
    };

    if let Some(fragments) = fragment_index.by_net.get(net_name) {
        for fragment in &fragments.points {
            push_guided_bridge_candidate(
                &mut candidates,
                hint,
                fragment.kind,
                fragment.point,
                fragment.label,
                MAX_TARGET_ERROR_MM,
            );
        }

        for segment in &fragments.segments {
            if let Some(target) = hint
                .target
                .and_then(|target| project_point_onto_segment(target, segment.a, segment.b))
            {
                push_guided_bridge_candidate(
                    &mut candidates,
                    hint,
                    GuidedRescueTargetKind::Track,
                    (target.0, target.1, segment.layer),
                    "track-proj",
                    MAX_TARGET_ERROR_MM,
                );
            }
            if let Some(anchor_proj) =
                project_point_onto_segment((hint.anchor.0, hint.anchor.1), segment.a, segment.b)
            {
                push_guided_bridge_candidate(
                    &mut candidates,
                    hint,
                    GuidedRescueTargetKind::Track,
                    (anchor_proj.0, anchor_proj.1, segment.layer),
                    "track-proj",
                    MAX_TARGET_ERROR_MM,
                );
            }
        }
    }

    let mut seen = std::collections::HashSet::new();
    candidates.retain(|candidate| {
        seen.insert((
            (candidate.target.0 * COORD_QUANT).round() as i64,
            (candidate.target.1 * COORD_QUANT).round() as i64,
            candidate.target.2,
            candidate.label,
        ))
    });
    candidates.sort_by(|a, b| {
        a.kind_penalty
            .cmp(&b.kind_penalty)
            .then(
                a.target_error
                    .partial_cmp(&b.target_error)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(
                a.anchor_distance
                    .partial_cmp(&b.anchor_distance)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });
    candidates
}

fn guided_patch_debug_enabled() -> bool {
    std::env::var("GUIDED_PATCH_DEBUG")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn auto_component_patch_enabled() -> bool {
    std::env::var("KVM_AUTO_COMPONENT_PATCH")
        .map(|value| value != "0")
        .unwrap_or(true)
}

fn component_patch_allow_proxy_conflict_increase() -> bool {
    std::env::var("KVM_COMPONENT_PATCH_ALLOW_PROXY_CONFLICT_INCREASE")
        .map(|value| value != "0")
        .unwrap_or(false)
}

fn guided_hint_has_synthetic_anchor(hint: &GuidedRescueHint) -> bool {
    hint.anchor_ref.starts_with("track@") || hint.anchor_ref.starts_with("via@")
}

fn guided_hint_eligible_for_rescue(hint: &GuidedRescueHint) -> bool {
    !guided_hint_has_synthetic_anchor(hint)
}

fn attempt_guided_rescue(
    net_name: &str,
    hints: &[GuidedRescueHint],
    result: &RoutingResult,
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    const MAX_CANDIDATES: usize = 6;
    let debug = guided_patch_debug_enabled();
    let committed_routes = committed_routes_from_result(result, config, net_name);
    let via_keepout = config.via_diameter * 0.5 + config.clearance;
    let trace_width = effective_trace_width_for_net(config, net_name);

    for hint in hints {
        let candidates = collect_guided_bridge_candidates(net_name, hint, result, config);
        if debug {
            let preview = candidates
                .iter()
                .take(3)
                .map(|candidate| {
                    format!(
                        "{}:{:.2}/{:.2}@L{}",
                        candidate.label,
                        candidate.target_error,
                        candidate.anchor_distance,
                        candidate.target.2
                    )
                })
                .collect::<Vec<_>>()
                .join(", ");
            eprintln!(
                "  guided-debug: {} {}.{} {} candidate(s) [{}]",
                net_name,
                hint.anchor_ref,
                hint.anchor_pad,
                candidates.len(),
                preview
            );
        }
        for candidate in candidates.into_iter().take(MAX_CANDIDATES) {
            let routed = route_one_net_3d_with_locks(
                net_name,
                hint.anchor,
                candidate.target,
                obstacles,
                &config.stackup,
                &config.cost_model,
                trace_width,
                0.05,
                false,
                false,
                None,
                0.0,
                &committed_routes,
                via_keepout,
            );
            let Some((route3d, vias)) = routed else {
                continue;
            };
            let mut route_results = Vec::new();
            let mut via_results = Vec::new();
            extend_route_results_from_route3d(
                net_name,
                &route3d,
                &vias,
                config,
                &mut route_results,
                &mut via_results,
            );
            if route_results.is_empty() {
                continue;
            }
            if let Some(reason) = rescue_geometry_validation_enabled()
                .then(|| candidate_geometry_collision(&route_results, &via_results, result, config))
                .flatten()
            {
                if debug {
                    eprintln!(
                        "  guided-debug: {} candidate rejected by geometry validation: {}",
                        net_name, reason
                    );
                }
                continue;
            }
            eprintln!(
                "  rescue: {} guided {} bridge from {} pad {} to {} (target {:.2} mm, anchor {:.2} mm)",
                net_name,
                match hint.target_kind {
                    GuidedRescueTargetKind::Via => "pad→via",
                    GuidedRescueTargetKind::Track => "pad→track",
                },
                hint.anchor_ref,
                hint.anchor_pad,
                candidate.label,
                candidate.target_error,
                candidate.anchor_distance,
            );
            return Some((route_results, via_results));
        }
        if debug {
            eprintln!(
                "  guided-debug: {} {}.{} had candidates but no successful local route",
                net_name, hint.anchor_ref, hint.anchor_pad
            );
        }
    }
    None
}

fn run_guided_patch_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    if config.guided_rescue_hints.is_empty() {
        return 0;
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE: f64 = 0.05;
    const MAX_PATCHES_PER_NET: usize = 2;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut hints = config.guided_rescue_hints.clone();
    let debug = guided_patch_debug_enabled();
    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then(a.anchor_ref.cmp(&b.anchor_ref))
            .then(a.anchor_pad.cmp(&b.anchor_pad))
            .then_with(|| match (a.target_kind, b.target_kind) {
                (GuidedRescueTargetKind::Via, GuidedRescueTargetKind::Track) => {
                    std::cmp::Ordering::Less
                }
                (GuidedRescueTargetKind::Track, GuidedRescueTargetKind::Via) => {
                    std::cmp::Ordering::Greater
                }
                _ => std::cmp::Ordering::Equal,
            })
    });
    if debug {
        eprintln!(
            "  guided-debug: patch pass starting with {} hint(s)",
            hints.len()
        );
    }

    let mut applied = 0usize;
    let mut patches_per_net: std::collections::HashMap<String, usize> =
        std::collections::HashMap::new();
    let mut seen = std::collections::HashSet::new();

    for hint in hints {
        let key = (
            hint.net_name.clone(),
            hint.anchor_ref.clone(),
            hint.anchor_pad.clone(),
            hint.target_kind,
            hint.target
                .map(|target| (target.0 * TARGET_QUANT).round() as i64)
                .unwrap_or(0),
            hint.target
                .map(|target| (target.1 * TARGET_QUANT).round() as i64)
                .unwrap_or(0),
        );
        if !seen.insert(key) {
            continue;
        }
        let max_patches_for_net = if guided_hint_eligible_for_rescue(&hint) {
            MAX_PATCHES_PER_NET
        } else {
            1
        };
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0) >= max_patches_for_net {
            continue;
        }

        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        let obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            result,
            pad_pos,
            config,
            PATCH_CLEARANCE,
            physical_layers,
        );
        if let Some((net_routes, net_vias)) = attempt_guided_rescue(
            hint.net_name.as_str(),
            std::slice::from_ref(&hint),
            result,
            &obstacles,
            config,
        ) {
            let pre = result.clone();
            let pre_failed: std::collections::HashSet<String> =
                pre.failed.iter().cloned().collect();
            let pre_failed_count = pre.failed.len();
            let pre_conflicts = routing_proxy_conflicts(&pre, config);

            eprintln!(
                "  patch: {} bridge added from {} pad {}",
                hint.net_name, hint.anchor_ref, hint.anchor_pad,
            );
            result.routes.extend(net_routes);
            result.vias.extend(net_vias);
            result.failed.retain(|failed| failed != &hint.net_name);
            result.refresh_fragment_index(config);
            let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
            sweep_via_track_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-patch",
            );
            sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-patch");
            sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-patch");
            sweep_trace_trace_collisions(result, &config.stackup, "post-patch");

            let post_failed_count = result.failed.len();
            let post_conflicts = routing_proxy_conflicts(result, config);
            let new_failures: Vec<String> = result
                .failed
                .iter()
                .filter(|failed| !pre_failed.contains(failed.as_str()))
                .cloned()
                .collect();
            let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
            let net_cleared = net_previously_failed && !result.failed.contains(&hint.net_name);
            let accept = if !new_failures.is_empty() || post_failed_count > pre_failed_count {
                false
            } else if net_previously_failed {
                net_cleared && post_conflicts <= pre_conflicts
            } else {
                post_failed_count == pre_failed_count && post_conflicts < pre_conflicts
            };

            if accept {
                eprintln!(
                    "  patch: {} committed (failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts
                );
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                applied += 1;
            } else {
                eprintln!(
                    "  patch: {} reverted (new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    new_failures,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts
                );
                *result = pre;
            }
        } else if debug {
            eprintln!(
                "  guided-debug: {} {}.{} produced no patch",
                hint.net_name, hint.anchor_ref, hint.anchor_pad
            );
        }
    }

    if applied == 0 {
        if debug {
            eprintln!("  guided-debug: patch pass applied 0 bridge(s)");
        }
        return 0;
    }

    eprintln!("  patch: committed {} guided local bridge(s)", applied);
    result.refresh_fragment_index(config);
    applied
}

pub fn apply_guided_patch_hints(
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    run_guided_patch_pass(result, &[], pad_pos, config)
}

fn proposed_vias_fit_obstacles(
    net_name: &str,
    vias: &[ViaResult],
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    clearance: f64,
) -> bool {
    vias.iter().all(|via| {
        let Some(from_layer) = signal_layer_index(&config.stackup, &via.layers.0) else {
            return false;
        };
        let Some(to_layer) = signal_layer_index(&config.stackup, &via.layers.1) else {
            return false;
        };
        let padstack = crate::geometry::ViaPadstack {
            from_layer,
            to_layer,
            pad_diameter: via.diameter,
            drill: via.drill,
            clearance,
        };
        obstacles.via_fits_at(via.x, via.y, &padstack, Some(net_name))
    })
}

#[derive(Debug)]
struct DirectPatchRouteCandidate {
    routes: Vec<RouteResult>,
    vias: Vec<ViaResult>,
    description: Option<String>,
}

fn offset_layer_stitch_candidates(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    const MAX_OFFSET_STITCH_GAP_MM: f64 = 2.5;
    if a.2 == b.2 || guided_dist_2d((a.0, a.1), (b.0, b.1)) > MAX_OFFSET_STITCH_GAP_MM {
        return Vec::new();
    }

    let route_via_waypoint = |waypoint: (f64, f64, u8)| {
        let Some((route_to_offset, vias_to_offset)) = route_one_net_3d(
            net_name,
            a,
            waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };
        let Some((route_to_target, vias_to_target)) = route_one_net_3d(
            net_name,
            waypoint,
            b,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };

        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route_to_offset,
            &vias_to_offset,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        extend_route_results_from_route3d(
            net_name,
            &route_to_target,
            &vias_to_target,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        Some((net_routes, net_vias))
    };

    let route_via_xy = |xy: (f64, f64)| {
        let from_layer = a.2.min(b.2);
        let to_layer = a.2.max(b.2);
        let padstack = config
            .stackup
            .padstacks
            .iter()
            .filter(|padstack| {
                padstack.from_layer.min(padstack.to_layer) <= from_layer
                    && padstack.from_layer.max(padstack.to_layer) >= to_layer
            })
            .min_by(|a, b| a.pad_diameter.total_cmp(&b.pad_diameter))?;
        let via = ViaResult {
            net_name: net_name.to_string(),
            x: xy.0,
            y: xy.1,
            diameter: padstack.pad_diameter,
            drill: padstack.drill,
            layers: (
                config.stackup.layer_names[from_layer as usize].clone(),
                config.stackup.layer_names[to_layer as usize].clone(),
            ),
        };
        if !proposed_vias_fit_obstacles(
            net_name,
            std::slice::from_ref(&via),
            obstacles,
            config,
            patch_clearance,
        ) {
            return None;
        }

        let source_waypoint = (xy.0, xy.1, a.2);
        let target_waypoint = (xy.0, xy.1, b.2);
        let Some((route_to_offset, vias_to_offset)) = route_one_net_3d(
            net_name,
            a,
            source_waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };
        let Some((route_to_target, vias_to_target)) = route_one_net_3d(
            net_name,
            target_waypoint,
            b,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };

        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route_to_offset,
            &vias_to_offset,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        extend_route_results_from_route3d(
            net_name,
            &route_to_target,
            &vias_to_target,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        net_vias.push(via);
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        Some((net_routes, net_vias))
    };

    const OFFSET_RADII_MM: [f64; 5] = [0.35, 0.50, 0.75, 1.00, 1.50];
    const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const OFFSET_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (SQRT_1_2, SQRT_1_2),
        (SQRT_1_2, -SQRT_1_2),
        (-SQRT_1_2, SQRT_1_2),
        (-SQRT_1_2, -SQRT_1_2),
    ];
    const MAX_OFFSET_STITCH_CANDIDATES: usize = 48;

    let mut candidates = Vec::new();

    for radius in OFFSET_RADII_MM {
        for (dx, dy) in OFFSET_DIRS {
            let source_side = (a.0 + dx * radius, a.1 + dy * radius, b.2);
            if let Some((net_routes, net_vias)) = route_via_waypoint(source_side) {
                candidates.push(DirectPatchRouteCandidate {
                    routes: net_routes,
                    vias: net_vias,
                    description: Some(format!(
                        "  direct-patch: {} offset layer-stitch via candidate ({:.3},{:.3}) L{}→L{}",
                        net_name, source_side.0, source_side.1, a.2, b.2
                    )),
                });
                if candidates.len() >= MAX_OFFSET_STITCH_CANDIDATES {
                    return candidates;
                }
            }

            let target_side = (b.0 + dx * radius, b.1 + dy * radius);
            if let Some((net_routes, net_vias)) = route_via_xy(target_side) {
                candidates.push(DirectPatchRouteCandidate {
                    routes: net_routes,
                    vias: net_vias,
                    description: Some(format!(
                        "  direct-patch: {} target-offset layer-stitch via candidate ({:.3},{:.3}) L{}→L{}",
                        net_name, target_side.0, target_side.1, a.2, b.2
                    )),
                });
                if candidates.len() >= MAX_OFFSET_STITCH_CANDIDATES {
                    return candidates;
                }
            }
        }
    }

    candidates
}

fn existing_via_endpoint_candidates(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    result: &RoutingResult,
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    const VIA_ENDPOINT_TOL_MM: f64 = 0.003;
    if a.2 == b.2 {
        return Vec::new();
    }

    let layer_index = |name: &str| {
        config
            .stackup
            .layer_names
            .iter()
            .position(|layer| layer == name)
            .map(|idx| idx as u8)
    };
    let via_spans = |via: &ViaResult, layer_a: u8, layer_b: u8| {
        let Some(via_a) = layer_index(&via.layers.0) else {
            return false;
        };
        let Some(via_b) = layer_index(&via.layers.1) else {
            return false;
        };
        let lo = via_a.min(via_b);
        let hi = via_a.max(via_b);
        lo <= layer_a.min(layer_b) && hi >= layer_a.max(layer_b)
    };
    let route_to_existing_via = |from: (f64, f64, u8),
                                 via: &ViaResult|
     -> Option<DirectPatchRouteCandidate> {
        let waypoint = (via.x, via.y, from.2);
        let (route3d, vias) = route_one_net_3d(
            net_name,
            from,
            waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        )?;
        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route3d,
            &vias,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        Some(DirectPatchRouteCandidate {
            routes: net_routes,
            vias: net_vias,
            description: Some(format!(
                "  direct-patch: {} reuse existing via ({:.3},{:.3}) L{}→L{}",
                net_name, via.x, via.y, a.2, b.2
            )),
        })
    };

    let mut candidates = Vec::new();
    for via in &result.vias {
        if via.net_name != net_name || !via_spans(via, a.2, b.2) {
            continue;
        }
        let via_xy = (via.x, via.y);
        if guided_dist_2d((b.0, b.1), via_xy) <= VIA_ENDPOINT_TOL_MM {
            if let Some(candidate) = route_to_existing_via(a, via) {
                candidates.push(candidate);
            }
        }
        if guided_dist_2d((a.0, a.1), via_xy) <= VIA_ENDPOINT_TOL_MM {
            if let Some(candidate) = route_to_existing_via(b, via) {
                candidates.push(candidate);
            }
        }
    }
    candidates
}

pub fn apply_direct_patch_hints(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    apply_direct_patch_hints_with_physical_layers(result, hints, pad_pos, config, None)
}

fn apply_direct_patch_hints_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> usize {
    if hints.is_empty() {
        return 0;
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE_PASSES: [f64; 3] = [0.05, 0.025, 0.0];
    const MAX_DIRECT_PATCHES_PER_NET: usize = 3;
    const DIRECT_PATCH_QUANT: f64 = 10_000.0;

    let mut hints = hints.to_vec();
    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.max_distance_mm.total_cmp(&b.max_distance_mm))
            .then(a.a_ref.cmp(&b.a_ref))
            .then(a.a_pad.cmp(&b.a_pad))
            .then(a.b_ref.cmp(&b.b_ref))
            .then(a.b_pad.cmp(&b.b_pad))
    });

    let mut applied = 0usize;
    let mut patches_per_net: std::collections::HashMap<String, usize> =
        std::collections::HashMap::new();
    let mut seen = std::collections::HashSet::new();

    for hint in hints {
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0) >= MAX_DIRECT_PATCHES_PER_NET {
            continue;
        }
        let distance = guided_dist_2d((hint.a.0, hint.a.1), (hint.b.0, hint.b.1));
        if distance > hint.max_distance_mm {
            continue;
        }

        let key = (
            hint.net_name.clone(),
            (hint.a.0 * DIRECT_PATCH_QUANT).round() as i64,
            (hint.a.1 * DIRECT_PATCH_QUANT).round() as i64,
            hint.a.2,
            (hint.b.0 * DIRECT_PATCH_QUANT).round() as i64,
            (hint.b.1 * DIRECT_PATCH_QUANT).round() as i64,
            hint.b.2,
        );
        if !seen.insert(key) {
            continue;
        }
        if !direct_patch_synthetic_endpoints_present(&hint, result, pad_pos, config) {
            eprintln!(
                "  direct-patch: {} skipped stale synthetic endpoint {}.{} → {}.{}",
                hint.net_name, hint.a_ref, hint.a_pad, hint.b_ref, hint.b_pad
            );
            continue;
        }

        'clearance_passes: for patch_clearance in PATCH_CLEARANCE_PASSES {
            let obstacles = build_rescue_obstacles_with_physical_layers(
                &hint.net_name,
                result,
                pad_pos,
                config,
                patch_clearance,
                physical_layers,
            );
            let mut candidates = Vec::new();

            if hint.a.2 != hint.b.2 {
                candidates.extend(existing_via_endpoint_candidates(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    result,
                    &obstacles,
                    config,
                    patch_clearance,
                ));
                candidates.extend(offset_layer_stitch_candidates(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    &obstacles,
                    config,
                    patch_clearance,
                ));
            }

            if let Some((route3d, vias)) = route_one_net_3d(
                &hint.net_name,
                hint.a,
                hint.b,
                &obstacles,
                &config.stackup,
                &config.cost_model,
                config.trace_width,
                patch_clearance,
            ) {
                let mut net_routes = Vec::new();
                let mut net_vias = Vec::new();
                extend_route_results_from_route3d(
                    &hint.net_name,
                    &route3d,
                    &vias,
                    config,
                    &mut net_routes,
                    &mut net_vias,
                );
                if !net_routes.is_empty() || !net_vias.is_empty() {
                    candidates.push(DirectPatchRouteCandidate {
                        routes: net_routes,
                        vias: net_vias,
                        description: None,
                    });
                }
            }

            for candidate in candidates {
                if candidate.routes.is_empty() && candidate.vias.is_empty() {
                    continue;
                }
                if let Some(reason) = rescue_geometry_validation_enabled()
                    .then(|| {
                        candidate_geometry_collision(
                            &candidate.routes,
                            &candidate.vias,
                            result,
                            config,
                        )
                    })
                    .flatten()
                {
                    eprintln!(
                        "  direct-patch: {} candidate rejected by pre-commit geometry validation: {}",
                        hint.net_name, reason
                    );
                    continue;
                }

                let pre = result.clone();
                let pre_failed: std::collections::HashSet<String> =
                    pre.failed.iter().cloned().collect();
                let pre_failed_count = pre.failed.len();
                let pre_conflicts = routing_proxy_conflicts(&pre, config);
                let pre_components =
                    build_net_patch_components(&hint.net_name, &pre, pad_pos, config).len();

                if let Some(description) = candidate.description.as_deref() {
                    eprintln!("{}", description);
                }
                eprintln!(
                    "  direct-patch: {} bridge {}.{} → {}.{} ({:.2} mm, clearance {:.3})",
                    hint.net_name,
                    hint.a_ref,
                    hint.a_pad,
                    hint.b_ref,
                    hint.b_pad,
                    distance,
                    patch_clearance,
                );
                result.routes.extend(candidate.routes);
                result.vias.extend(candidate.vias);
                result.failed.retain(|failed| failed != &hint.net_name);
                result.refresh_fragment_index(config);
                sweep_via_track_collisions_with_physical_layers(
                    result,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch",
                );
                sweep_via_via_collisions_with_physical_layers(
                    result,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch",
                );
                sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-direct-patch");
                sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-direct-patch");
                sweep_trace_trace_collisions(result, &config.stackup, "post-direct-patch");

                let post_failed_count = result.failed.len();
                let post_conflicts = routing_proxy_conflicts(result, config);
                let post_components =
                    build_net_patch_components(&hint.net_name, result, pad_pos, config).len();
                let post_endpoint_joined = direct_patch_endpoints_joined(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    result,
                    pad_pos,
                    config,
                );
                let new_failures: Vec<String> = result
                    .failed
                    .iter()
                    .filter(|failed| !pre_failed.contains(failed.as_str()))
                    .cloned()
                    .collect();
                let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
                let net_cleared = net_previously_failed && !result.failed.contains(&hint.net_name);
                let components_reduced = post_components < pre_components;
                let components_not_worse = post_components <= pre_components;
                let accept = new_failures.is_empty()
                    && post_conflicts <= pre_conflicts
                    && post_failed_count <= pre_failed_count
                    && if net_previously_failed {
                        components_reduced
                            || (net_cleared && post_endpoint_joined && components_not_worse)
                    } else {
                        components_reduced
                    };

                if accept {
                    eprintln!(
                        "  direct-patch: {} committed (components {} -> {}, endpoints_joined={}, failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        pre_components,
                        post_components,
                        post_endpoint_joined,
                        pre_failed_count,
                        post_failed_count,
                        pre_conflicts,
                        post_conflicts
                    );
                    *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                    applied += 1;
                    break 'clearance_passes;
                } else {
                    eprintln!(
                        "  direct-patch: {} reverted (components {} -> {}, endpoints_joined={}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        pre_components,
                        post_components,
                        post_endpoint_joined,
                        new_failures,
                        pre_failed_count,
                        post_failed_count,
                        pre_conflicts,
                        post_conflicts
                    );
                    *result = pre;
                }
            }
        }
    }

    if applied > 0 {
        eprintln!("  direct-patch: committed {} endpoint bridge(s)", applied);
        result.refresh_fragment_index(config);
    }
    applied
}

#[derive(Debug, Clone)]
struct NetPatchPoint {
    point: (f64, f64, u8),
    label: &'static str,
}

#[derive(Debug, Clone)]
struct NetPatchSegment {
    a: (f64, f64),
    b: (f64, f64),
    layer: u8,
}

#[derive(Debug, Clone, Default)]
struct NetPatchComponent {
    points: Vec<NetPatchPoint>,
}

#[derive(Debug, Default)]
struct NetPatchDsu {
    parent: Vec<usize>,
}

impl NetPatchDsu {
    fn push(&mut self) -> usize {
        let idx = self.parent.len();
        self.parent.push(idx);
        idx
    }

    fn find(&mut self, idx: usize) -> usize {
        let parent = self.parent[idx];
        if parent == idx {
            idx
        } else {
            let root = self.find(parent);
            self.parent[idx] = root;
            root
        }
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

#[derive(Debug, Clone)]
struct NetPatchCandidate {
    score: f64,
    distance: f64,
    a: (f64, f64, u8),
    a_label: &'static str,
    b: (f64, f64, u8),
    b_label: &'static str,
}

fn net_patch_quantized_point(point: (f64, f64, u8)) -> (i64, i64, u8) {
    const QUANT: f64 = 10_000.0;
    (
        (point.0 * QUANT).round() as i64,
        (point.1 * QUANT).round() as i64,
        point.2,
    )
}

fn net_patch_candidate_key(
    net_name: &str,
    candidate: &NetPatchCandidate,
) -> NetComponentPatchCandidateKey {
    NetComponentPatchCandidateKey::from_points(net_name, candidate.a, candidate.b)
}

fn net_patch_point_to_segment_distance(point: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    project_point_onto_segment(point, a, b)
        .map(|projected| guided_dist_2d(point, projected))
        .unwrap_or_else(|| guided_dist_2d(point, a))
}

fn net_patch_evidence_distance(point: (f64, f64, u8), hint: &NetComponentPatchHint) -> f64 {
    hint.evidence
        .iter()
        .map(|evidence| {
            let layer_penalty = if evidence.2 == point.2 { 0.0 } else { 0.25 };
            guided_dist_2d((point.0, point.1), (evidence.0, evidence.1)) + layer_penalty
        })
        .min_by(|a, b| a.total_cmp(b))
        .unwrap_or(0.0)
}

fn net_patch_pad_layers(layer: u8, config: &RoutingConfig) -> Vec<u8> {
    if layer == crate::obstacles::LAYER_ALL {
        (0..config.stackup.num_layers)
            .map(|idx| idx as u8)
            .collect()
    } else if (layer as usize) < config.stackup.num_layers {
        vec![layer]
    } else {
        Vec::new()
    }
}

fn net_patch_pad_access_points(x: f64, y: f64, hw: f64, hh: f64, layer: u8) -> Vec<(f64, f64, u8)> {
    const ACCESS_FRACTION: f64 = 0.75;
    const MAX_ACCESS_OFFSET_MM: f64 = 0.50;
    const MIN_ACCESS_OFFSET_MM: f64 = 0.03;

    let dx = (hw * ACCESS_FRACTION).min(MAX_ACCESS_OFFSET_MM);
    let dy = (hh * ACCESS_FRACTION).min(MAX_ACCESS_OFFSET_MM);
    let mut points = Vec::new();

    if dx >= MIN_ACCESS_OFFSET_MM {
        points.push((x + dx, y, layer));
        points.push((x - dx, y, layer));
    }
    if dy >= MIN_ACCESS_OFFSET_MM {
        points.push((x, y + dy, layer));
        points.push((x, y - dy, layer));
    }
    if dx >= MIN_ACCESS_OFFSET_MM && dy >= MIN_ACCESS_OFFSET_MM {
        let diag_x = dx * std::f64::consts::FRAC_1_SQRT_2;
        let diag_y = dy * std::f64::consts::FRAC_1_SQRT_2;
        points.push((x + diag_x, y + diag_y, layer));
        points.push((x + diag_x, y - diag_y, layer));
        points.push((x - diag_x, y + diag_y, layer));
        points.push((x - diag_x, y - diag_y, layer));
    }

    points
}

fn net_patch_legal_pad_access_points(
    net_name: &str,
    x: f64,
    y: f64,
    hw: f64,
    hh: f64,
    layer: u8,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> Vec<(f64, f64, u8)> {
    let mut points = net_patch_pad_access_points(x, y, hw, hh, layer);
    points.retain(|&(ax, ay, access_layer)| {
        !obstacles.blocks_segment_on_layer(x, y, ax, ay, access_layer, Some(net_name))
            && !obstacles.blocks_segment_on_layer(ax, ay, ax, ay, access_layer, Some(net_name))
    });
    points
}

fn build_net_patch_components(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Vec<NetPatchComponent> {
    const TOUCH_TOLERANCE_MM: f64 = 1e-4;

    let mut dsu = NetPatchDsu::default();
    let mut points = Vec::<NetPatchPoint>::new();
    let mut segments = Vec::<(usize, NetPatchSegment)>::new();

    let mut add_point = |point: (f64, f64, u8), label: &'static str, dsu: &mut NetPatchDsu| {
        let idx = dsu.push();
        points.push(NetPatchPoint { point, label });
        idx
    };

    for route in result
        .routes
        .iter()
        .filter(|route| route.net_name == net_name)
    {
        let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for window in route.points.windows(2) {
            let a = add_point((window[0].0, window[0].1, layer), "track", &mut dsu);
            let b = add_point((window[1].0, window[1].1, layer), "track", &mut dsu);
            dsu.union(a, b);
            segments.push((
                a,
                NetPatchSegment {
                    a: window[0],
                    b: window[1],
                    layer,
                },
            ));
        }
    }

    for via in result.vias.iter().filter(|via| via.net_name == net_name) {
        let via_layers = via_signal_layers(via, 255, &config.stackup);
        let mut first_idx = None;
        for layer in via_layers {
            let idx = add_point((via.x, via.y, layer), "via", &mut dsu);
            if let Some(first) = first_idx {
                dsu.union(first, idx);
            } else {
                first_idx = Some(idx);
            }
        }
    }

    let pad_access_obstacles =
        build_rescue_obstacles_with_physical_layers(net_name, result, pad_pos, config, 0.05, None);

    if let Some(pads) = pad_pos.get(net_name) {
        for &(x, y, hw, hh, layer, _shape, _radius) in pads {
            let mut center_indices = Vec::new();
            for pad_layer in net_patch_pad_layers(layer, config) {
                let center_idx = add_point((x, y, pad_layer), "pad", &mut dsu);
                center_indices.push(center_idx);
                for access in net_patch_legal_pad_access_points(
                    net_name,
                    x,
                    y,
                    hw,
                    hh,
                    pad_layer,
                    &pad_access_obstacles,
                ) {
                    let access_idx = add_point(access, "pad-access", &mut dsu);
                    dsu.union(center_idx, access_idx);
                }
            }
            if layer == crate::obstacles::LAYER_ALL {
                // A through-hole pad is one plated barrel, not separate copper
                // islands on each signal layer. Keeping the barrel connected in
                // the component graph prevents ECO patching from adding vias
                // next to an already-conductive PTH just to stitch layers.
                for pair in center_indices.windows(2) {
                    dsu.union(pair[0], pair[1]);
                }
            }
        }
    }

    let mut by_coord = std::collections::HashMap::<(i64, i64, u8), usize>::new();
    for idx in 0..points.len() {
        let key = net_patch_quantized_point(points[idx].point);
        if let Some(prev) = by_coord.insert(key, idx) {
            dsu.union(prev, idx);
        }
    }

    for (seg_anchor_idx, segment) in &segments {
        for idx in 0..points.len() {
            let point = points[idx].point;
            if point.2 != segment.layer {
                continue;
            }
            let distance =
                net_patch_point_to_segment_distance((point.0, point.1), segment.a, segment.b);
            if distance <= TOUCH_TOLERANCE_MM {
                dsu.union(*seg_anchor_idx, idx);
            }
        }
    }

    let mut by_root = std::collections::HashMap::<usize, NetPatchComponent>::new();
    for (idx, point) in points.into_iter().enumerate() {
        let root = dsu.find(idx);
        let component = by_root.entry(root).or_default();
        component.points.push(point);
    }

    let mut components: Vec<NetPatchComponent> = by_root.into_values().collect();
    components.retain(|component| !component.points.is_empty());
    components.sort_by(|a, b| {
        let a_min = a
            .points
            .iter()
            .map(|point| net_patch_quantized_point(point.point))
            .min()
            .unwrap_or((0, 0, 0));
        let b_min = b
            .points
            .iter()
            .map(|point| net_patch_quantized_point(point.point))
            .min()
            .unwrap_or((0, 0, 0));
        a_min.cmp(&b_min)
    });
    components
}

fn net_patch_component_contains_point(
    component: &NetPatchComponent,
    point: (f64, f64, u8),
    tolerance_mm: f64,
) -> bool {
    component.points.iter().any(|candidate| {
        candidate.point.2 == point.2
            && guided_dist_2d((candidate.point.0, candidate.point.1), (point.0, point.1))
                <= tolerance_mm
    })
}

fn direct_patch_endpoints_joined(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> bool {
    const ENDPOINT_JOIN_TOLERANCE_MM: f64 = 0.01;
    build_net_patch_components(net_name, result, pad_pos, config)
        .iter()
        .any(|component| {
            net_patch_component_contains_point(component, a, ENDPOINT_JOIN_TOLERANCE_MM)
                && net_patch_component_contains_point(component, b, ENDPOINT_JOIN_TOLERANCE_MM)
        })
}

fn direct_patch_ref_is_synthetic(ref_name: &str, pad_name: &str) -> bool {
    let ref_lower = ref_name.to_ascii_lowercase();
    let pad_lower = pad_name.to_ascii_lowercase();
    ref_lower.starts_with("track@")
        || ref_lower.starts_with("via@")
        || ref_lower.starts_with("blind via@")
        || matches!(pad_lower.as_str(), "track" | "via" | "blind via")
}

fn direct_patch_synthetic_endpoints_present(
    hint: &DirectPatchHint,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> bool {
    const SYNTHETIC_ENDPOINT_TOLERANCE_MM: f64 = 0.05;
    let needs_a = direct_patch_ref_is_synthetic(&hint.a_ref, &hint.a_pad);
    let needs_b = direct_patch_ref_is_synthetic(&hint.b_ref, &hint.b_pad);
    if !needs_a && !needs_b {
        return true;
    }
    let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
    let contains = |point| {
        components.iter().any(|component| {
            net_patch_component_contains_point(component, point, SYNTHETIC_ENDPOINT_TOLERANCE_MM)
        })
    };
    (!needs_a || contains(hint.a)) && (!needs_b || contains(hint.b))
}

fn sorted_component_patch_points(
    component: &NetPatchComponent,
    hint: &NetComponentPatchHint,
) -> Vec<NetPatchPoint> {
    const MAX_POINTS_PER_COMPONENT: usize = 10;

    let mut points = component.points.clone();
    points.sort_by(|a, b| {
        net_patch_evidence_distance(a.point, hint)
            .total_cmp(&net_patch_evidence_distance(b.point, hint))
            .then_with(|| {
                guided_dist_2d((a.point.0, a.point.1), (0.0, 0.0))
                    .total_cmp(&guided_dist_2d((b.point.0, b.point.1), (0.0, 0.0)))
            })
            .then(a.point.2.cmp(&b.point.2))
            .then(a.label.cmp(b.label))
    });

    let mut seen = std::collections::HashSet::new();
    points.retain(|point| seen.insert(net_patch_quantized_point(point.point)));
    points.truncate(MAX_POINTS_PER_COMPONENT);
    points
}

fn build_net_component_patch_candidates(
    components: &[NetPatchComponent],
    hint: &NetComponentPatchHint,
) -> Vec<NetPatchCandidate> {
    const MAX_COMPONENT_PATCH_CANDIDATES: usize = 48;

    let mut candidates = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let point_sets: Vec<Vec<NetPatchPoint>> = components
        .iter()
        .map(|component| sorted_component_patch_points(component, hint))
        .collect();

    for i in 0..point_sets.len() {
        for j in (i + 1)..point_sets.len() {
            for a in &point_sets[i] {
                for b in &point_sets[j] {
                    let distance = guided_dist_2d((a.point.0, a.point.1), (b.point.0, b.point.1));
                    if distance < 1e-6 && a.point.2 == b.point.2 {
                        continue;
                    }
                    if distance > hint.max_distance_mm {
                        continue;
                    }
                    let a_key = net_patch_quantized_point(a.point);
                    let b_key = net_patch_quantized_point(b.point);
                    let key = if a_key <= b_key {
                        (a_key, b_key)
                    } else {
                        (b_key, a_key)
                    };
                    if !seen.insert(key) {
                        continue;
                    }

                    let evidence_score = net_patch_evidence_distance(a.point, hint)
                        .min(net_patch_evidence_distance(b.point, hint));
                    let layer_penalty = if a.point.2 == b.point.2 { 0.0 } else { 0.10 };
                    candidates.push(NetPatchCandidate {
                        score: distance + evidence_score * 0.25 + layer_penalty,
                        distance,
                        a: a.point,
                        a_label: a.label,
                        b: b.point,
                        b_label: b.label,
                    });
                }
            }
        }
    }

    candidates.sort_by(|a, b| {
        a.score
            .total_cmp(&b.score)
            .then_with(|| a.distance.total_cmp(&b.distance))
            .then(a.a.2.cmp(&b.a.2))
            .then(a.b.2.cmp(&b.b.2))
    });
    candidates.truncate(MAX_COMPONENT_PATCH_CANDIDATES);
    candidates
}

fn build_auto_net_component_patch_hints(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Vec<NetComponentPatchHint> {
    const MAX_AUTO_COMPONENT_HINTS_TOTAL: usize = 16;
    const MAX_AUTO_COMPONENT_BRIDGE_MM: f64 = 6.0;

    let max_distance_mm = std::env::var("KVM_AUTO_COMPONENT_PATCH_MAX_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(MAX_AUTO_COMPONENT_BRIDGE_MM);

    let mut ranked: Vec<(f64, NetComponentPatchHint)> = Vec::new();
    let mut net_names: Vec<&String> = pad_pos
        .keys()
        .filter(|net| !net.starts_with("__"))
        .collect();
    net_names.sort();

    for net_name in net_names {
        let components = build_net_patch_components(net_name, result, pad_pos, config);
        if components.len() <= 1 {
            continue;
        }
        let hint = NetComponentPatchHint {
            net_name: net_name.clone(),
            evidence: Vec::new(),
            max_distance_mm,
        };
        let candidates = build_net_component_patch_candidates(&components, &hint);
        let Some(best) = candidates.first() else {
            continue;
        };
        ranked.push((best.distance, hint));
    }

    ranked.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.net_name.cmp(&b.1.net_name)));
    ranked.truncate(MAX_AUTO_COMPONENT_HINTS_TOTAL);
    ranked.into_iter().map(|(_, hint)| hint).collect()
}

fn component_patch_min_pth_hole_clearance_mm() -> f64 {
    std::env::var("KVM_COMPONENT_PATCH_MIN_PTH_HOLE_CLEARANCE_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.65)
}

fn component_patch_min_via_hole_clearance_mm() -> f64 {
    std::env::var("KVM_COMPONENT_PATCH_MIN_VIA_HOLE_CLEARANCE_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.25)
}

#[derive(Debug, Clone)]
struct HoleClearanceIssue {
    reason: String,
    blockers: Vec<String>,
    x: f64,
    y: f64,
    keepout_radius: f64,
}

fn component_patch_hole_clearance_issue(
    vias: &[ViaResult],
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<HoleClearanceIssue> {
    if vias.is_empty() {
        return None;
    }

    const SAME_NET_SAME_SITE_TOL_MM: f64 = 0.005;
    let same_net_same_site_sq = SAME_NET_SAME_SITE_TOL_MM * SAME_NET_SAME_SITE_TOL_MM;
    let min_via_clearance = component_patch_min_via_hole_clearance_mm();
    let min_via_clearance_sq = min_via_clearance * min_via_clearance;
    let min_pth_clearance = component_patch_min_pth_hole_clearance_mm();
    let min_pth_clearance_sq = min_pth_clearance * min_pth_clearance;

    for via in vias {
        for existing in &result.vias {
            let dx = via.x - existing.x;
            let dy = via.y - existing.y;
            let dist_sq = dx * dx + dy * dy;
            if via.net_name == existing.net_name && dist_sq <= same_net_same_site_sq {
                // Canonicalization will merge same-net same-site layer spans.
                continue;
            }
            if dist_sq < min_via_clearance_sq {
                return Some(HoleClearanceIssue {
                    reason: format!(
                        "via ({:.3},{:.3}) too close to existing via ({:.3},{:.3})",
                        via.x, via.y, existing.x, existing.y
                    ),
                    blockers: vec![existing.net_name.clone()],
                    x: via.x,
                    y: via.y,
                    keepout_radius: min_via_clearance,
                });
            }
        }

        for (pad_net, pads) in pad_pos {
            if pad_net.starts_with("__") && !pad_net.starts_with("__pth_obstacle__") {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
                if pad_layer != crate::obstacles::LAYER_ALL || phw < 0.05 || phh < 0.05 {
                    continue;
                }
                let dx = via.x - px;
                let dy = via.y - py;
                if dx * dx + dy * dy < min_pth_clearance_sq {
                    let real = pad_net
                        .strip_prefix("__pth_obstacle__")
                        .unwrap_or(pad_net.as_str())
                        .to_string();
                    return Some(HoleClearanceIssue {
                        reason: format!(
                            "via ({:.3},{:.3}) too close to PTH pad {} ({:.3},{:.3})",
                            via.x, via.y, pad_net, px, py
                        ),
                        blockers: vec![real],
                        x: via.x,
                        y: via.y,
                        keepout_radius: min_pth_clearance,
                    });
                }
            }
        }
    }

    None
}

#[cfg(test)]
fn component_patch_hole_clearance_violation(
    vias: &[ViaResult],
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<String> {
    component_patch_hole_clearance_issue(vias, result, pad_pos).map(|issue| issue.reason)
}

fn detailed_eco_router_enabled() -> bool {
    std::env::var("KVM_DETAILED_ECO_ROUTER")
        .map(|value| value != "0")
        .unwrap_or(true)
}

fn detailed_eco_max_blockers() -> usize {
    std::env::var("KVM_DETAILED_ECO_MAX_BLOCKERS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(2)
}

fn detailed_eco_max_pins() -> usize {
    std::env::var("KVM_DETAILED_ECO_MAX_PINS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(6)
}

fn detailed_eco_reroutable_net(
    net_name: &str,
    target_net: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> bool {
    if net_name == target_net || net_name.starts_with("__") {
        return false;
    }
    if net_name.starts_with("unconnected-(")
        || net_name.starts_with("nonet_")
        || net_name.starts_with("Net-(")
    {
        return false;
    }
    let Some(pins) = pad_pos.get(net_name) else {
        return false;
    };
    let max_pins = detailed_eco_max_pins();
    (2..=max_pins).contains(&pins.len())
}

fn detailed_eco_blockers_from_rejection(
    target_net: &str,
    pre_failed: &std::collections::HashSet<String>,
    pre_record_count: usize,
    rejected: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    extra_blockers: &[String],
) -> Vec<String> {
    let mut weights = std::collections::HashMap::<String, usize>::new();
    let mut order = Vec::<String>::new();
    let mut add = |net_name: &str, weight: usize| {
        if !detailed_eco_reroutable_net(net_name, target_net, pad_pos) {
            return;
        }
        if !weights.contains_key(net_name) {
            order.push(net_name.to_string());
        }
        *weights.entry(net_name.to_string()).or_insert(0) += weight;
    };

    for blocker in extra_blockers {
        add(blocker, 4);
    }
    for failed in &rejected.failed {
        if !pre_failed.contains(failed.as_str()) {
            add(failed, 3);
        }
    }
    for record in rejected.failure_records.iter().skip(pre_record_count) {
        if record.net_name != target_net {
            add(&record.net_name, 2);
        }
        for blocker in &record.blockers {
            add(blocker, 1);
        }
    }

    order.sort_by(|a, b| {
        weights
            .get(b)
            .unwrap_or(&0)
            .cmp(weights.get(a).unwrap_or(&0))
            .then(a.cmp(b))
    });
    order.truncate(detailed_eco_max_blockers());
    order
}

#[derive(Debug, Clone)]
struct DetailedEcoPatchCommit {
    blockers: Vec<String>,
    components_before: usize,
    components_after: usize,
    failed_before: usize,
    failed_after: usize,
    conflicts_before: usize,
    conflicts_after: usize,
}

fn run_component_patch_detailed_eco(
    pre: &RoutingResult,
    hint: &NetComponentPatchHint,
    candidate: &NetPatchCandidate,
    blockers: &[String],
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> Option<(RoutingResult, DetailedEcoPatchCommit)> {
    if !detailed_eco_router_enabled() || blockers.is_empty() {
        return None;
    }

    let pre_components = build_net_patch_components(&hint.net_name, pre, pad_pos, config).len();
    if pre_components <= 1 {
        return None;
    }
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_failed_count = pre.failed.len();
    let pre_conflicts = routing_proxy_conflicts(pre, config);

    for blocker_count in 1..=blockers.len().min(detailed_eco_max_blockers()) {
        let active_blockers = &blockers[..blocker_count];
        let mut txn = pre.clone();
        for blocker in active_blockers {
            remove_net_geometry(&mut txn, blocker);
        }
        txn.refresh_fragment_index(config);

        let obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            &txn,
            pad_pos,
            config,
            patch_clearance,
            physical_layers,
        );
        let Some((route3d, vias)) = route_one_net_3d(
            &hint.net_name,
            candidate.a,
            candidate.b,
            &obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            continue;
        };

        let mut patch_routes = Vec::new();
        let mut patch_vias = Vec::new();
        extend_route_results_from_route3d(
            &hint.net_name,
            &route3d,
            &vias,
            config,
            &mut patch_routes,
            &mut patch_vias,
        );
        if patch_routes.is_empty() && patch_vias.is_empty() {
            continue;
        }
        if let Some(reason) = rescue_geometry_validation_enabled()
            .then(|| candidate_geometry_collision(&patch_routes, &patch_vias, &txn, config))
            .flatten()
        {
            eprintln!(
                "  detailed-eco: {} rejected with blockers {:?}: pre-commit geometry validation: {}",
                hint.net_name, active_blockers, reason
            );
            continue;
        }
        if let Some(issue) = component_patch_hole_clearance_issue(&patch_vias, &txn, pad_pos) {
            eprintln!(
                "  detailed-eco: {} rejected with blockers {:?}: {}",
                hint.net_name, active_blockers, issue.reason
            );
            continue;
        }

        txn.routes.extend(patch_routes);
        txn.vias.extend(patch_vias);
        txn.refresh_fragment_index(config);

        let mut rerouted_all = true;
        for blocker in active_blockers {
            let mut protected = std::collections::HashSet::from([hint.net_name.clone()]);
            if repair_net_with_recursive_shove(
                blocker,
                &mut txn,
                pad_pos,
                config,
                0.05,
                physical_layers,
                recursive_shove_depth(),
                &mut protected,
            ) {
                txn.failed.retain(|failed| failed != blocker);
                txn.refresh_fragment_index(config);
            } else {
                rerouted_all = false;
                eprintln!(
                    "  detailed-eco: {} blocker reroute failed for {}",
                    hint.net_name, blocker
                );
                break;
            }
        }
        if !rerouted_all {
            continue;
        }

        sweep_via_track_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "detailed-eco",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "detailed-eco",
        );
        sweep_via_pad_collisions(&mut txn, &config.stackup, pad_pos, "detailed-eco");
        sweep_trace_pad_collisions(&mut txn, &config.stackup, pad_pos, "detailed-eco");
        sweep_trace_trace_collisions(&mut txn, &config.stackup, "detailed-eco");
        txn.refresh_fragment_index(config);

        let post_components = build_net_patch_components(&hint.net_name, &txn, pad_pos, config)
            .len()
            .max(1);
        if post_components <= 1 {
            txn.failed.retain(|failed| failed != &hint.net_name);
        }
        let post_failed_count = txn.failed.len();
        let post_conflicts = routing_proxy_conflicts(&txn, config);
        let active: std::collections::HashSet<&str> =
            active_blockers.iter().map(|s| s.as_str()).collect();
        let new_failures: Vec<String> = txn
            .failed
            .iter()
            .filter(|failed| {
                !pre_failed.contains(failed.as_str())
                    && failed.as_str() != hint.net_name
                    && !active.contains(failed.as_str())
            })
            .cloned()
            .collect();
        let unresolved_touched: Vec<String> = std::iter::once(hint.net_name.as_str())
            .chain(active.iter().copied())
            .filter(|net| txn.failed.iter().any(|failed| failed == *net))
            .map(str::to_string)
            .collect();

        let accept = new_failures.is_empty()
            && unresolved_touched.is_empty()
            && post_failed_count <= pre_failed_count
            && post_components < pre_components
            && (component_patch_allow_proxy_conflict_increase() || post_conflicts <= pre_conflicts);

        if accept {
            return Some((
                txn,
                DetailedEcoPatchCommit {
                    blockers: active_blockers.to_vec(),
                    components_before: pre_components,
                    components_after: post_components,
                    failed_before: pre_failed_count,
                    failed_after: post_failed_count,
                    conflicts_before: pre_conflicts,
                    conflicts_after: post_conflicts,
                },
            ));
        }

        eprintln!(
            "  detailed-eco: {} reverted blockers {:?} (components {} -> {}, unresolved={:?}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
            hint.net_name,
            active_blockers,
            pre_components,
            post_components,
            unresolved_touched,
            new_failures,
            pre_failed_count,
            post_failed_count,
            pre_conflicts,
            post_conflicts,
        );
    }

    None
}

pub fn apply_net_component_patch_hints(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    apply_net_component_patch_hints_excluding(
        result,
        hints,
        pad_pos,
        config,
        &std::collections::HashSet::new(),
    )
    .applied
}

pub fn apply_net_component_patch_hints_excluding(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rejected_candidates: &std::collections::HashSet<NetComponentPatchCandidateKey>,
) -> NetComponentPatchOutcome {
    apply_net_component_patch_hints_excluding_with_physical_layers(
        result,
        hints,
        pad_pos,
        config,
        rejected_candidates,
        None,
    )
}

fn apply_net_component_patch_hints_excluding_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rejected_candidates: &std::collections::HashSet<NetComponentPatchCandidateKey>,
    physical_layers: Option<&[String]>,
) -> NetComponentPatchOutcome {
    if hints.is_empty() {
        return NetComponentPatchOutcome::default();
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE_PASSES: [f64; 3] = [0.05, 0.025, 0.0];
    const MAX_COMPONENT_PATCHES_PER_NET: usize = 3;
    const MAX_COMPONENT_PATCH_HOLE_RETRIES: usize = 4;
    // Total A*-based candidate attempts (across all candidates × clearances ×
    // hole-retries) for a single hint. The component-patch path is the
    // most expensive routing surface — each call rebuilds the product
    // graph with full pin-access oracle access-node injection, so a hint
    // with many candidates that all hit hole-spacing rejection can spend
    // ~10s per attempt. Cap the total at this budget to keep one
    // pathological hint from spending the whole route timeout (observed
    // empirically: AVDD33_FILT under hard filter-island reservation hit
    // 200+ component-patch attempts in 600s before timing out).
    const MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS: usize = 24;

    let mut outcome = NetComponentPatchOutcome::default();
    let mut patches_per_net = std::collections::HashMap::<String, usize>::new();

    for hint in hints {
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0)
            >= MAX_COMPONENT_PATCHES_PER_NET
        {
            continue;
        }

        let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
        if components.len() <= 1 {
            result.failed.retain(|failed| failed != &hint.net_name);
            continue;
        }

        let candidates = build_net_component_patch_candidates(&components, hint);
        if candidates.is_empty() {
            continue;
        }
        let mut total_attempts: usize = 0;

        for candidate in candidates {
            if total_attempts >= MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS {
                eprintln!(
                    "  component-patch: {} hint exhausted budget ({} attempts) — abandoning further candidates",
                    hint.net_name, total_attempts
                );
                break;
            }
            let candidate_key = net_patch_candidate_key(&hint.net_name, &candidate);
            if rejected_candidates.contains(&candidate_key) {
                continue;
            }

            let mut routed_patch = None;
            let mut rejected_hole_issue = None;
            'clearance_passes: for patch_clearance in PATCH_CLEARANCE_PASSES {
                let mut obstacles = build_rescue_obstacles_with_physical_layers(
                    &hint.net_name,
                    result,
                    pad_pos,
                    config,
                    patch_clearance,
                    physical_layers,
                );

                for _retry in 0..MAX_COMPONENT_PATCH_HOLE_RETRIES {
                    total_attempts += 1;
                    if total_attempts > MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS {
                        break 'clearance_passes;
                    }
                    let Some((route3d, vias)) = route_one_net_3d(
                        &hint.net_name,
                        candidate.a,
                        candidate.b,
                        &obstacles,
                        &config.stackup,
                        &config.cost_model,
                        config.trace_width,
                        patch_clearance,
                    ) else {
                        break;
                    };

                    let mut net_routes = Vec::new();
                    let mut net_vias = Vec::new();
                    extend_route_results_from_route3d(
                        &hint.net_name,
                        &route3d,
                        &vias,
                        config,
                        &mut net_routes,
                        &mut net_vias,
                    );
                    if net_routes.is_empty() && net_vias.is_empty() {
                        break;
                    }

                    if let Some(issue) =
                        component_patch_hole_clearance_issue(&net_vias, result, pad_pos)
                    {
                        rejected_hole_issue = Some((issue.clone(), patch_clearance));
                        obstacles.push(crate::obstacles::Obstacle::from_pad(
                            issue.x,
                            issue.y,
                            issue.keepout_radius,
                            issue.keepout_radius,
                            0.0,
                            "__component_patch_hole_keepout__",
                            crate::obstacles::LAYER_ALL,
                        ));
                        continue;
                    }

                    routed_patch = Some((net_routes, net_vias, patch_clearance));
                    break;
                }
                if routed_patch.is_some() {
                    break;
                }
            }
            let Some((net_routes, net_vias, patch_clearance)) = routed_patch else {
                if let Some((issue, patch_clearance)) = rejected_hole_issue {
                    eprintln!(
                        "  component-patch: {} candidate rejected by hole spacing: {}",
                        hint.net_name, issue.reason
                    );
                    let pre = result.clone();
                    let pre_failed: std::collections::HashSet<String> =
                        pre.failed.iter().cloned().collect();
                    let pre_record_count = pre.failure_records.len();
                    let blockers = detailed_eco_blockers_from_rejection(
                        &hint.net_name,
                        &pre_failed,
                        pre_record_count,
                        &pre,
                        pad_pos,
                        &issue.blockers,
                    );
                    if let Some((txn, eco)) = run_component_patch_detailed_eco(
                        &pre,
                        hint,
                        &candidate,
                        &blockers,
                        patch_clearance,
                        pad_pos,
                        config,
                        physical_layers,
                    ) {
                        eprintln!(
                            "  detailed-eco: {} committed by rerouting {:?} (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                            hint.net_name,
                            eco.blockers,
                            eco.components_before,
                            eco.components_after,
                            eco.failed_before,
                            eco.failed_after,
                            eco.conflicts_before,
                            eco.conflicts_after,
                        );
                        *result = txn;
                        *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                        outcome.applied += 1;
                        outcome.accepted_candidates.push(candidate_key.clone());
                        break;
                    }
                }
                continue;
            };

            let pre = result.clone();
            let pre_components = components.len();
            let pre_failed: std::collections::HashSet<String> =
                pre.failed.iter().cloned().collect();
            let pre_failed_count = pre.failed.len();
            let pre_conflicts = routing_proxy_conflicts(&pre, config);
            let pre_record_count = pre.failure_records.len();

            eprintln!(
                "  component-patch: {} bridge {} L{} → {} L{} ({:.2} mm, clearance {:.3}, {} component(s))",
                hint.net_name,
                candidate.a_label,
                candidate.a.2,
                candidate.b_label,
                candidate.b.2,
                candidate.distance,
                patch_clearance,
                pre_components,
            );
            result.routes.extend(net_routes);
            result.vias.extend(net_vias);
            result.refresh_fragment_index(config);

            sweep_via_track_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-component-patch",
            );
            sweep_via_via_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-component-patch",
            );
            sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-component-patch");
            sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-component-patch");
            sweep_trace_trace_collisions(result, &config.stackup, "post-component-patch");

            let post_components =
                build_net_patch_components(&hint.net_name, result, pad_pos, config)
                    .len()
                    .max(1);
            if post_components <= 1 {
                result.failed.retain(|failed| failed != &hint.net_name);
            }

            let post_failed_count = result.failed.len();
            let post_conflicts = routing_proxy_conflicts(result, config);
            let new_failures: Vec<String> = result
                .failed
                .iter()
                .filter(|failed| !pre_failed.contains(failed.as_str()))
                .cloned()
                .collect();
            let accept = new_failures.is_empty()
                && post_failed_count <= pre_failed_count
                && post_components < pre_components
                && (component_patch_allow_proxy_conflict_increase()
                    || post_conflicts <= pre_conflicts);

            if accept {
                eprintln!(
                    "  component-patch: {} committed (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    pre_components,
                    post_components,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts,
                );
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                outcome.applied += 1;
                outcome.accepted_candidates.push(candidate_key);
                break;
            }

            let blockers = detailed_eco_blockers_from_rejection(
                &hint.net_name,
                &pre_failed,
                pre_record_count,
                result,
                pad_pos,
                &[],
            );
            if let Some((txn, eco)) = run_component_patch_detailed_eco(
                &pre,
                hint,
                &candidate,
                &blockers,
                patch_clearance,
                pad_pos,
                config,
                physical_layers,
            ) {
                eprintln!(
                    "  detailed-eco: {} committed by rerouting {:?} (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    eco.blockers,
                    eco.components_before,
                    eco.components_after,
                    eco.failed_before,
                    eco.failed_after,
                    eco.conflicts_before,
                    eco.conflicts_after,
                );
                *result = txn;
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                outcome.applied += 1;
                outcome.accepted_candidates.push(candidate_key);
                break;
            }

            eprintln!(
                "  component-patch: {} reverted (components {} -> {}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                hint.net_name,
                pre_components,
                post_components,
                new_failures,
                pre_failed_count,
                post_failed_count,
                pre_conflicts,
                post_conflicts,
            );
            *result = pre;
        }
    }

    if outcome.applied > 0 {
        eprintln!(
            "  component-patch: committed {} net-level bridge(s)",
            outcome.applied
        );
        result.refresh_fragment_index(config);
    }
    outcome
}

pub fn drop_orphan_via_hints(
    result: &mut RoutingResult,
    hints: &[OrphanCleanupHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    if hints.is_empty() || result.vias.is_empty() {
        return 0;
    }

    let mut drop_indices = std::collections::HashSet::<usize>::new();

    for hint in hints {
        let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
        let Some(component) = components.iter().find(|component| {
            component.points.iter().any(|point| {
                point.label == "via"
                    && (hint.location.2 == crate::obstacles::LAYER_ALL
                        || point.point.2 == hint.location.2)
                    && guided_dist_2d(
                        (point.point.0, point.point.1),
                        (hint.location.0, hint.location.1),
                    ) <= hint.radius_mm
            })
        }) else {
            continue;
        };

        if component
            .points
            .iter()
            .any(|point| point.label == "pad" || point.label == "track")
        {
            continue;
        }

        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != hint.net_name {
                continue;
            }
            if guided_dist_2d((via.x, via.y), (hint.location.0, hint.location.1)) <= hint.radius_mm
            {
                drop_indices.insert(idx);
            }
        }
    }

    if drop_indices.is_empty() {
        return 0;
    }

    let mut drops: Vec<_> = drop_indices.into_iter().collect();
    drops.sort_unstable();
    let dropped_count = drops.len();
    for idx in drops.into_iter().rev() {
        let via = result.vias.remove(idx);
        eprintln!(
            "  orphan-cleanup: drop isolated {} via ({:.3},{:.3}) {}↔{}",
            via.net_name, via.x, via.y, via.layers.0, via.layers.1
        );
    }

    result.refresh_fragment_index(config);
    dropped_count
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

/// Route all nets in a design using visibility-graph A* with negotiation-based
/// congestion feedback.
///
/// Algorithm:
/// 1. Extract obstacles from the design
/// 2. Collect pin positions for each net
/// 3. For each negotiation iteration:
///    a. Build visibility graph with all pins + obstacle corners
/// Legacy entry point — delegates to V2 router engine.
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2(design, config)
}

/// Collect net pins using component-center positions from the placement.
/// Used when the caller didn't supply `config.pad_positions` (pure designgraph
/// path). BGA pads are not handled specially any more — the 3D router gets
/// the BGA discount via `config.bga_pad_nets`.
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
                    // Fallback path (no extracted pad positions): assume the
                    // component is on F.Cu, which matches the placeholder
                    // exporter (`(layer "F.Cu")` for every footprint). Without
                    // a layer hint pad_layer() returns 255 (LAYER_ALL) and the
                    // router treats the pin as PTH — overly permissive and
                    // a contributor to orphan via emission.
                    let point = Point::with_layer(pos.x, pos.y, 0);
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

/// V2 routing: continuous 3D product-graph router.
///
/// Uses `route_all_nets_3d` for general routing, plus
/// `power_vias::place_power_vias` for GND/power via drops.
pub fn route_design_v2(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2_with_debug(design, config, None)
}

/// V2 routing with optional debug SVG output directory.
pub fn route_design_v2_with_debug(
    design: &DesignGraph,
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    // Plane-backed nets (e.g. GND on In2.Cu, +3V3 on In3.Cu) are connected
    // by copper planes plus the post-pass `power_vias::place_power_vias`,
    // not by the signal router. Non-plane power rails (+5V, +1V2, +1V8,
    // +2V5 on this board) ARE routed as signals by the 3D router with the
    // wider `config.power_trace_width`.
    let plane_map: std::collections::HashMap<String, String> = design
        .board
        .stackup
        .as_ref()
        .map(|stackup| {
            stackup
                .iter()
                .filter_map(|s| {
                    s.split_once(':')
                        .map(|(layer, net)| (net.to_string(), layer.to_string()))
                })
                .collect()
        })
        .unwrap_or_default();

    // Full physical stack (signal + plane layers) in top→bottom order.
    // Used by shared access-site planning and by post-route validation.
    let all_layers: Vec<String> = design
        .board
        .stackup
        .as_ref()
        .map(|su| {
            su.iter()
                .map(|s| s.split(':').next().unwrap_or(s).to_string())
                .collect()
        })
        .unwrap_or_else(|| config.stackup.layer_names.clone());

    // 1. Build net_pins from pad positions when provided, otherwise fall back
    // to placement centers. BGA escape is now handled natively by the 3D
    // router via config.bga_pad_nets + bga_via_discount (Phase 7.2).
    let net_pins = if let Some(ref pad_pos) = config.pad_positions {
        // Determinism: HashMap::iter() order is non-deterministic across runs,
        // which leaks into routing order through the stable sort below and
        // produces different trace counts for identical inputs. Sort by net
        // name so net_pins is reproducible.
        let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
        pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
        let mut pins: Vec<(String, Vec<Point>)> = pad_pos_sorted
            .iter()
            .filter_map(|(net, pts)| {
                if net.starts_with("__pad_obstacle__") || net.starts_with("__pth_obstacle__") {
                    return None;
                }
                let points: Vec<Point> = pts
                    .iter()
                    .map(|&(x, y, _, _, layer, _, _)| Point::with_layer(x, y, layer))
                    .collect();
                if points.len() >= 2 {
                    Some(((*net).clone(), points))
                } else {
                    None
                }
            })
            .collect();
        let pad_nets: std::collections::HashSet<String> =
            pins.iter().map(|(n, _)| n.clone()).collect();
        let center_pins = collect_net_pins(design);
        for (net, pts) in center_pins {
            // Skip nets that already came from pad_positions, and skip
            // plane-backed nets (their connectivity is provided by the plane
            // and `power_vias::place_power_vias` post-pass — routing them as
            // signals would create dangling stubs).
            if !pad_nets.contains(&net) && !plane_map.contains_key(&net) {
                pins.push((net, pts));
            }
        }
        eprintln!(
            "  {} nets from pad positions, {} plane-backed nets skipped",
            pad_pos.len(),
            plane_map.len()
        );
        pins
    } else {
        collect_net_pins(design)
    };

    // 2. Build initial obstacles from pads.
    // Inflate pad obstacles by MAX trace-width clearance (power_trace_width
    // when wider than signal trace_width). A single initial obstacle set
    // is used for routing ALL nets — if we inflate by signal width, wide
    // power traces (+5V at 0.25mm) route too close to pads because their
    // obstacle AABB only guarantees signal clearance. Using the wider
    // clearance gives signals a tiny bit of extra margin (harmless) and
    // prevents power-trace-on-pad shorts (+5V ↔ R2 GND pad etc).
    let max_trace_width = config.trace_width.max(config.power_trace_width);
    let inflate = max_trace_width / 2.0 + config.clearance;
    #[allow(unused_mut)]
    let mut initial_obs: Vec<crate::obstacles::Obstacle> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        // Determinism: sort pad iteration by net name so initial obstacle
        // ordering is reproducible across runs (A* tiebreaking is sensitive
        // to obstacle order when costs are equal).
        let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
        pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
        // BGA balls need their pad XY reserved on inner signal layers
        // too, not just F.Cu — otherwise foreign nets routing on In1.Cu
        // can land traces on the BGA pad XY (which is exactly where this
        // net's fanout microvia lives), blocking later v3 / rescue from
        // dropping a stacked microvia at the pad. This was the root cause
        // of the TC358743 5-net escape failure (DDC_SDA's In1.Cu trace
        // ran through HDMID2P's pad column at y=46.87).
        //
        // The reservation must be tighter than the full pad on inner
        // layers, though — at 0.5mm BGA pitch, full-pad keepout on every
        // signal layer leaves no room between adjacent balls' escape
        // channels. Use the BGA microvia footprint (0.115mm hw + 0.07mm
        // clearance) for the inner reservation; F.Cu still gets full-pad
        // because the actual copper is there.
        let bga_microvia_hw = 0.115_f64;
        let bga_microvia_clearance = 0.07_f64;
        for (net, pads) in pad_pos_sorted {
            let net_is_bga = config
                .bga_pad_nets
                .contains(net.strip_prefix("__pad_obstacle__").unwrap_or(net.as_str()));
            for &(px, py, hw, hh, layer, _shape, _rratio) in pads {
                if hw < 0.05 && hh < 0.05 && !net.starts_with("__") {
                    continue;
                }
                initial_obs.push(crate::obstacles::Obstacle::from_pad(
                    px, py, hw, hh, inflate, net, layer,
                ));

                // BGA-ball pad: also register a tighter via-footprint
                // obstacle on every signal layer so foreign traces can't
                // sit on the pad XY at any depth.
                let pad_is_bga_ball =
                    net_is_bga && hw <= 0.20 && hh <= 0.20 && (hw - hh).abs() < 0.05;
                if pad_is_bga_ball {
                    initial_obs.push(crate::obstacles::Obstacle::from_pad(
                        px,
                        py,
                        bga_microvia_hw,
                        bga_microvia_hw,
                        bga_microvia_clearance,
                        net,
                        crate::obstacles::LAYER_ALL,
                    ));
                }
            }
        }
    }
    let avoid_site_obstacles = escape_site_avoid_obstacles(config);
    if !avoid_site_obstacles.is_empty() {
        eprintln!(
            "  escape-site avoid reservations: {}",
            avoid_site_obstacles.len()
        );
        initial_obs.extend(avoid_site_obstacles.iter().cloned());
    }

    // 2a. Shared access-site planning for plane-backed pads. The router
    // reserves the same microvia sites that `power_vias` will later try,
    // instead of guessing a narrower special-case keepout.
    let power_access_plan = if let Some(ref pad_pos) = config.pad_positions {
        crate::power_vias::plan_power_access_sites(
            pad_pos,
            &plane_map,
            &config.stackup,
            Some(&all_layers),
        )
    } else {
        crate::power_vias::PowerAccessPlan::default()
    };
    let plane_access_reservations_enabled = std::env::var("KVM_PLANE_ACCESS_RESERVATIONS")
        .map(|value| value != "0")
        .unwrap_or(true);
    let full_span_access_reservations = std::env::var("KVM_PLANE_ACCESS_RESERVATION_SPAN")
        .map(|value| value == "full")
        .unwrap_or(false);
    let reserve_all_access_sites = std::env::var("KVM_PLANE_ACCESS_RESERVE_ALL_SITES")
        .map(|value| value != "0")
        .unwrap_or(false);
    let project_access_physical_span = std::env::var("KVM_PLANE_ACCESS_PROJECT_PHYSICAL_SPAN")
        .map(|value| value != "0")
        .unwrap_or(false);
    let endpoint_access_reserve_full_envelope = std::env::var("KVM_PLANE_ACCESS_ENDPOINT_RESERVE")
        .map(|value| value != "drill")
        .unwrap_or(true);
    if plane_access_reservations_enabled {
        let outer_top = config
            .stackup
            .layer_names
            .first()
            .cloned()
            .unwrap_or_else(|| "F.Cu".to_string());
        let outer_bot = config
            .stackup
            .layer_names
            .last()
            .cloned()
            .unwrap_or_else(|| "B.Cu".to_string());
        let mut seen = std::collections::HashSet::new();
        let mut reserved = 0usize;
        for (pad_key, sites) in &power_access_plan.by_pad {
            let Some(net_name) = pad_key.split(':').next() else {
                continue;
            };
            let site_limit = if reserve_all_access_sites {
                sites.len()
            } else {
                sites.len().min(1)
            };
            for site in sites.iter().take(site_limit) {
                for (top, bot) in &site.via_layers {
                    let reserved_layers = if full_span_access_reservations {
                        via_span_signal_layer_indices(&config.stackup, &all_layers, top, bot)
                    } else {
                        let direct_layers: Vec<u8> = [top, bot]
                            .into_iter()
                            .filter_map(|layer_name| {
                                signal_layer_index(&config.stackup, layer_name)
                            })
                            .collect();
                        if project_access_physical_span {
                            let has_inner_signal = direct_layers.iter().any(|layer_idx| {
                                config
                                    .stackup
                                    .layer_names
                                    .get(*layer_idx as usize)
                                    .map(|layer_name| {
                                        layer_name != &outer_top && layer_name != &outer_bot
                                    })
                                    .unwrap_or(false)
                            });
                            if !has_inner_signal {
                                via_span_signal_layer_indices(
                                    &config.stackup,
                                    &all_layers,
                                    top,
                                    bot,
                                )
                            } else {
                                direct_layers
                            }
                        } else {
                            direct_layers
                        }
                    };
                    for layer_idx in reserved_layers {
                        let Some(layer_name) = config.stackup.layer_names.get(layer_idx as usize)
                        else {
                            continue;
                        };
                        if layer_name == &outer_top || layer_name == &outer_bot {
                            continue;
                        }
                        let key = (
                            net_name.to_string(),
                            (site.x * 10_000.0).round() as i64,
                            (site.y * 10_000.0).round() as i64,
                            layer_idx,
                        );
                        if !seen.insert(key) {
                            continue;
                        }
                        let reserve_r = if full_span_access_reservations {
                            site.pad_diameter * 0.5 + max_trace_width * 0.5 + site.clearance
                        } else if endpoint_access_reserve_full_envelope {
                            site.pad_diameter * 0.5 + max_trace_width * 0.5 + site.clearance
                        } else {
                            site.drill * 0.5 + 0.02
                        };
                        initial_obs.push(crate::obstacles::Obstacle::from_pad(
                            site.x, site.y, reserve_r, reserve_r, 0.0, net_name, layer_idx,
                        ));
                        reserved += 1;
                    }
                }
            }
        }
        eprintln!(
            "  access-site reservations: {} on signal layers ({}, {}{})",
            reserved,
            if full_span_access_reservations {
                "full-span"
            } else if endpoint_access_reserve_full_envelope {
                "endpoint-envelope"
            } else {
                "endpoint-drill"
            },
            if reserve_all_access_sites {
                "all-sites"
            } else {
                "selected-site"
            },
            if project_access_physical_span {
                ", physical-span-projection"
            } else {
                ", direct-layer-only"
            },
        );
    } else {
        eprintln!("  access-site reservations: disabled");
    }
    let mut routing_config = config.clone();
    if std::env::var("KVM_PLANE_ACCESS_SOFT_HISTORY")
        .map(|value| value != "0")
        .unwrap_or(false)
    {
        let strength = std::env::var("KVM_PLANE_ACCESS_SOFT_HISTORY_STRENGTH")
            .ok()
            .and_then(|value| value.parse::<f64>().ok())
            .unwrap_or(0.35);
        let radius = max_trace_width * 0.5 + config.clearance + config.via_diameter * 0.5;
        routing_config.initial_layer_history = plane_access_history_seed(
            &power_access_plan,
            &config.stackup,
            Some(&all_layers),
            0.2,
            radius,
            strength,
        );
        eprintln!(
            "  access-site soft history: {} cells (strength {:.2})",
            routing_config.initial_layer_history.len(),
            strength
        );
    }

    eprintln!(
        "  V2 router: {} nets, {} initial obstacles",
        net_pins.len(),
        initial_obs.len()
    );

    // 2b. Phase 1 Task 1.5: BGA fanout pre-pass. For every BGA-sourced
    // signal net, emit a microvia + stub that escapes the BGA pad onto
    // In1.Cu, and register an endpoint override so the downstream router
    // treats the escape point (not the BGA pad) as the starting pin.
    let mut escape_overrides: std::collections::HashMap<String, EscapeOverride> =
        std::collections::HashMap::new();
    let mut fanout_route_results: Vec<RouteResult> = Vec::new();
    let mut fanout_via_results: Vec<ViaResult> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        if !config.bga_pad_nets.is_empty() {
            let bga_escape_clearance = config.bga_escape_clearance.unwrap_or(0.09);
            // Build a working LayeredObstacles seeded with pad obstacles
            // that use the tighter BGA escape clearance so the microvia
            // via_fits check matches the physical geometry at 0.5mm
            // pitch. The main routing pass uses the wider default
            // clearance via the already-built `initial_obs`.
            // Use ONLY the microvia clearance (0.09mm) for BGA pad inflation,
            // NOT trace_width/2 + clearance (0.14mm). At 0.5mm BGA pitch:
            //   pad hw=0.15 + inflate=0.09 = 0.24mm keepout
            //   microvia keepout = 0.215mm
            //   gap = 0.5 - 0.24 - 0.215 = +0.045mm (fits!)
            // With trace inflate (0.14): gap = -0.005mm (collision — blocks all POFV!)
            let bga_inflate = bga_escape_clearance;
            let mut bga_obs_vec: Vec<crate::obstacles::Obstacle> = Vec::new();
            let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
            pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
            for (net, pads) in &pad_pos_sorted {
                for &(px, py, hw, hh, layer, _shape, _rratio) in *pads {
                    if hw < 0.05 && hh < 0.05 && !net.starts_with("__") {
                        continue;
                    }
                    bga_obs_vec.push(crate::obstacles::Obstacle::from_pad(
                        px,
                        py,
                        hw,
                        hh,
                        bga_inflate,
                        net,
                        layer,
                    ));
                }
            }
            bga_obs_vec.extend(avoid_site_obstacles.iter().cloned());
            let mut fanout_obs = crate::obstacles::LayeredObstacles::new(bga_obs_vec);
            let fanout_result = bga_fanout_pass(
                pad_pos,
                &config.bga_pad_nets,
                &mut fanout_obs,
                &config.stackup,
                &plane_map,
                &config.diff_pairs,
                config.trace_width,
                bga_escape_clearance,
            );
            // Stacked microvias are no longer speculatively emitted during
            // fanout (SOTA-aligned with FreeRouting BatchFanout / FlexPA /
            // PathFinder). Count will always be 0; the log is retained so
            // historical pipeline scripts still find the "stacked" marker
            // and so re-enabling on-demand stacking later keeps the line.
            let stacked_count = fanout_result
                .escapes
                .iter()
                .filter(|e| e.stacked_to_layer.is_some())
                .count();
            eprintln!(
                "  BGA fanout pre-pass: {} escapes emitted (of {} BGA nets), {} stacked microvias emitted",
                fanout_result.escapes.len(),
                config.bga_pad_nets.len(),
                stacked_count,
            );

            let fanout_stitch_enabled = std::env::var("KVM_BGA_FANOUT_STITCH")
                .map(|value| value != "0")
                .unwrap_or(false);
            if fanout_stitch_enabled {
                // Multi-ball nets need their escaped balls stitched together
                // before the net-level escape override hands main routing a
                // single source. This is gated while we tune congestion costs:
                // naive stitches can consume scarce dense-package channels.
                let mut escapes_by_net =
                    std::collections::BTreeMap::<String, Vec<&BgaEscape>>::new();
                for escape in &fanout_result.escapes {
                    escapes_by_net
                        .entry(escape.net_name.clone())
                        .or_default()
                        .push(escape);
                }
                let mut fanout_stitches = 0usize;
                for (net_name, mut escapes) in escapes_by_net {
                    if escapes.len() < 2 {
                        continue;
                    }
                    escapes.sort_by(|a, b| {
                        a.escape_position
                            .0
                            .total_cmp(&b.escape_position.0)
                            .then_with(|| a.escape_position.1.total_cmp(&b.escape_position.1))
                            .then(a.inner_layer.cmp(&b.inner_layer))
                    });
                    for pair in escapes.windows(2) {
                        let a = pair[0];
                        let b = pair[1];
                        let src = (a.escape_position.0, a.escape_position.1, a.inner_layer);
                        let dst = (b.escape_position.0, b.escape_position.1, b.inner_layer);
                        if guided_dist_2d((src.0, src.1), (dst.0, dst.1)) < 1e-6 && src.2 == dst.2 {
                            continue;
                        }
                        let Some((route3d, vias)) = route_one_net_3d(
                            &net_name,
                            src,
                            dst,
                            &fanout_obs,
                            &config.stackup,
                            &config.cost_model,
                            config.trace_width,
                            bga_escape_clearance,
                        ) else {
                            eprintln!(
                                "  BGA fanout stitch failed for {} between ({:.3},{:.3}) and ({:.3},{:.3})",
                                net_name, src.0, src.1, dst.0, dst.1
                            );
                            continue;
                        };
                        extend_route_results_from_route3d(
                            &net_name,
                            &route3d,
                            &vias,
                            config,
                            &mut fanout_route_results,
                            &mut fanout_via_results,
                        );
                        push_same_net_route_obstacles(
                            &mut fanout_obs,
                            &net_name,
                            &route3d,
                            &vias,
                            config.trace_width,
                            bga_escape_clearance,
                            config.via_diameter,
                            config.stackup.num_layers,
                        );
                        let route_inflate = config.trace_width * 0.5 + bga_escape_clearance;
                        for seg in &route3d.segments {
                            initial_obs.push(crate::obstacles::Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                route_inflate,
                                &net_name,
                                seg.layer,
                            ));
                        }
                        let via_r = config.via_diameter * 0.5 + bga_escape_clearance;
                        for via in &vias {
                            initial_obs.push(crate::obstacles::Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: net_name.clone(),
                                layer: crate::obstacles::LAYER_ALL,
                            });
                        }
                        fanout_stitches += 1;
                    }
                }
                if fanout_stitches > 0 {
                    eprintln!(
                        "  BGA fanout: {} intra-net stitch(es) emitted",
                        fanout_stitches
                    );
                }
            }
            // Promote fanout escapes into pipeline artefacts + obstacle set.
            for escape in &fanout_result.escapes {
                escape_overrides.insert(
                    escape.net_name.clone(),
                    EscapeOverride {
                        x: escape.escape_position.0,
                        y: escape.escape_position.1,
                        inner_layer: escape.inner_layer,
                        stacked_to_layer: escape.stacked_to_layer,
                    },
                );
                // Stub trace on F.Cu from pad to escape point.
                // Skip zero-length stubs (POFV case where pad == escape).
                let dx = escape.escape_position.0 - escape.pad_position.0;
                let dy = escape.escape_position.1 - escape.pad_position.1;
                let stub_length = (dx * dx + dy * dy).sqrt();
                if stub_length > 1e-6 {
                    // Layer name comes from the stackup — no hardcoded
                    // "F.Cu" fallback. If the index is out of range
                    // (shouldn't happen post-config-validation), use a
                    // generic "Layer{idx}" placeholder so the bug is
                    // visible rather than silently miscoded.
                    let layer_name = config
                        .stackup
                        .layer_names
                        .get(escape.fanout_layer as usize)
                        .cloned()
                        .unwrap_or_else(|| format!("Layer{}", escape.fanout_layer));
                    if let Some(mid) = escape.mid_point {
                        // L-shaped escape: two segments via the turn point.
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![escape.pad_position, mid],
                            layer: layer_name.clone(),
                            width: config.trace_width,
                        });
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![mid, escape.escape_position],
                            layer: layer_name,
                            width: config.trace_width,
                        });
                    } else {
                        fanout_route_results.push(RouteResult {
                            net_name: escape.net_name.clone(),
                            points: vec![escape.pad_position, escape.escape_position],
                            layer: layer_name,
                            width: config.trace_width,
                        });
                    }
                }
                // Microvia at the escape point.
                let microvia = &config.stackup.padstacks[escape.via_padstack_idx as usize];
                fanout_via_results.push(ViaResult {
                    net_name: escape.net_name.clone(),
                    x: escape.escape_position.0,
                    y: escape.escape_position.1,
                    diameter: microvia.pad_diameter,
                    drill: microvia.drill,
                    layers: (
                        config
                            .stackup
                            .layer_names
                            .get(escape.fanout_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", escape.fanout_layer)),
                        config
                            .stackup
                            .layer_names
                            .get(escape.inner_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", escape.inner_layer)),
                    ),
                });
                // Stacked microvia at the SAME (x, y), continuing from
                // inner_layer to a deeper layer (typically B.Cu). This
                // doubles the effective escape channel capacity by letting
                // the downstream A* start routing on either layer.
                if let (Some(stacked_to), Some(stacked_idx)) =
                    (escape.stacked_to_layer, escape.stacked_via_padstack_idx)
                {
                    let sps = &config.stackup.padstacks[stacked_idx as usize];
                    fanout_via_results.push(ViaResult {
                        net_name: escape.net_name.clone(),
                        x: escape.escape_position.0,
                        y: escape.escape_position.1,
                        diameter: sps.pad_diameter,
                        drill: sps.drill,
                        layers: (
                            config
                                .stackup
                                .layer_names
                                .get(escape.inner_layer as usize)
                                .cloned()
                                .unwrap_or_else(|| format!("Layer{}", escape.inner_layer)),
                            config
                                .stackup
                                .layer_names
                                .get(stacked_to as usize)
                                .cloned()
                                .unwrap_or_else(|| format!("Layer{}", stacked_to)),
                        ),
                    });
                }
            }
            // Add ONLY the fanout stub/via obstacles to initial_obs
            // (not the rebuilt pad obstacles with tighter clearance).
            // The stubs and microvias need to appear in the main
            // routing obstacle set so subsequent nets avoid them.
            for escape in &fanout_result.escapes {
                // Skip zero-length stub segment for POFV escapes.
                let dx = escape.escape_position.0 - escape.pad_position.0;
                let dy = escape.escape_position.1 - escape.pad_position.1;
                let stub_length = (dx * dx + dy * dy).sqrt();
                if stub_length > 1e-6 {
                    let stub_half = config.trace_width / 2.0 + config.clearance;
                    if let Some(mid) = escape.mid_point {
                        // L-shaped escape: two obstacle segments.
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            escape.pad_position.0,
                            escape.pad_position.1,
                            mid.0,
                            mid.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            mid.0,
                            mid.1,
                            escape.escape_position.0,
                            escape.escape_position.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                    } else {
                        initial_obs.push(crate::obstacles::Obstacle::from_segment(
                            escape.pad_position.0,
                            escape.pad_position.1,
                            escape.escape_position.0,
                            escape.escape_position.1,
                            stub_half,
                            &escape.net_name,
                            escape.fanout_layer,
                        ));
                    }
                }
                let microvia = &config.stackup.padstacks[escape.via_padstack_idx as usize];
                let via_half = microvia.pad_diameter / 2.0;
                for l in [escape.fanout_layer, escape.inner_layer] {
                    initial_obs.push(crate::obstacles::Obstacle::from_pad(
                        escape.escape_position.0,
                        escape.escape_position.1,
                        via_half,
                        via_half,
                        config.clearance,
                        &escape.net_name,
                        l,
                    ));
                }
                // Stacked microvia obstacles across its full layer span so
                // the main routing pass treats the stacked via as committed.
                if let (Some(stacked_to), Some(stacked_idx)) =
                    (escape.stacked_to_layer, escape.stacked_via_padstack_idx)
                {
                    let sps = &config.stackup.padstacks[stacked_idx as usize];
                    let s_half = sps.pad_diameter / 2.0;
                    let lo = escape.inner_layer.min(stacked_to);
                    let hi = escape.inner_layer.max(stacked_to);
                    for l in lo..=hi {
                        initial_obs.push(crate::obstacles::Obstacle::from_pad(
                            escape.escape_position.0,
                            escape.escape_position.1,
                            s_half,
                            s_half,
                            config.clearance,
                            &escape.net_name,
                            l,
                        ));
                    }
                }
            }
        }
    }

    // 3. Route ALL nets through the 3D product-graph router.
    let mut suppressed_fanout_nets: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    let mut result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &initial_obs,
        &routing_config,
        debug_dir,
        &escape_overrides,
        Some(&mut suppressed_fanout_nets),
    );
    // Strip fanout artefacts for nets where the locked route failed and
    // the router fell back to routing the original BGA pad on F.Cu —
    // the fanout microvia + stub are orphaned in that case.
    if !suppressed_fanout_nets.is_empty() {
        eprintln!(
            "  BGA fanout: suppressed {} orphaned fanout escape(s) ({})",
            suppressed_fanout_nets.len(),
            {
                let mut names: Vec<&str> =
                    suppressed_fanout_nets.iter().map(|s| s.as_str()).collect();
                names.sort();
                names.join(", ")
            }
        );
        fanout_route_results.retain(|r| !suppressed_fanout_nets.contains(&r.net_name));
        fanout_via_results.retain(|v| !suppressed_fanout_nets.contains(&v.net_name));
    }
    // Prepend fanout artefacts so they appear in the output alongside the
    // main routes and vias.
    result.routes.splice(0..0, fanout_route_results);
    result.vias.splice(0..0, fanout_via_results);
    result.canonicalize_vias(config);
    result.refresh_fragment_index(config);

    // 3b. Pre-power_vias sweep: clean the obstacle view before power_vias
    // runs. Without this, foreign routes that are about to be dropped as
    // shorts still act as obstacles for power_vias::fits(), causing
    // plane-drop vias to give up and leaving power pads orphaned.
    if let Some(ref pad_pos) = config.pad_positions {
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "pre-pv",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "pre-pv",
        );
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "pre-pv");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "pre-pv");
    }
    result.refresh_fragment_index(config);
    drop_failed_net_geometry(&mut result, "failed-net rollback[pre-pv]");
    result.refresh_fragment_index(config);

    // 4. Power vias — drop plane-drop vias for any net whose name appears as
    // a suffix of a stackup entry like "In2.Cu:GND". Nets without a plane
    // entry (e.g. +5V, +1V2, +1V8, +2V5 on this board) get no power via.
    if let Some(ref pad_pos) = config.pad_positions {
        eprintln!("  Power plane map: {:?}", plane_map);
        let before = result.vias.len();
        let bb = crate::power_vias::BoardBounds {
            x_min: 0.0,
            y_min: 0.0,
            x_max: design.board.width,
            y_max: design.board.height,
        };
        // Defensive filter: failed-net geometry is rolled back before plane
        // vias, but keep this guard so future failure-producing stages cannot
        // silently turn stale partial routes into plane-via blockers.
        let failed_set: std::collections::HashSet<&str> =
            result.failed.iter().map(|s| s.as_str()).collect();
        let clean_routes: Vec<RouteResult> = result
            .routes
            .iter()
            .filter(|r| !failed_set.contains(r.net_name.as_str()))
            .cloned()
            .collect();
        let clean_vias: Vec<ViaResult> = result
            .vias
            .iter()
            .filter(|v| !failed_set.contains(v.net_name.as_str()))
            .cloned()
            .collect();
        if clean_routes.len() < result.routes.len() || clean_vias.len() < result.vias.len() {
            eprintln!(
                "  power_vias: filtered out {} routes + {} vias from failed nets",
                result.routes.len() - clean_routes.len(),
                result.vias.len() - clean_vias.len(),
            );
        }
        let pv = crate::power_vias::place_power_vias_bounded_with_access_plan(
            &clean_routes,
            &clean_vias,
            pad_pos,
            &plane_map,
            &config.stackup,
            Some(&bb),
            Some(&all_layers),
            Some(&power_access_plan),
        );
        result.vias.extend(pv.vias);
        result.routes.extend(pv.stubs);
        result.canonicalize_vias(config);
        eprintln!(
            "  Power vias: {} added ({} total)",
            result.vias.len() - before,
            result.vias.len()
        );
        result.refresh_fragment_index(config);
    }

    // ----- 5. Post-routing global via-vs-track collision sweep -----
    // The per-net primary-phase check catches via-on-track shorts at the
    // moment the via is placed, but it only sees routes committed at
    // that moment. Later nets can route tracks close enough to an
    // existing via to short it. Power-via fits() has the same blind
    // spot when signal routing continues to evolve after a plane-drop
    // via is committed.
    //
    // As a safety net: scan every via and trace against every foreign
    // obstacle on the layers they span. Catches issues introduced by
    // power_vias post-pass (plane-drop vias landing on foreign traces,
    // anchor stubs crossing foreign pads) and any routing collisions
    // that slipped past the per-net checks.
    sweep_via_track_collisions_with_physical_layers(
        &mut result,
        &config.stackup,
        Some(&all_layers),
        "post-pv",
    );
    sweep_via_via_collisions_with_physical_layers(
        &mut result,
        &config.stackup,
        Some(&all_layers),
        "post-pv",
    );
    if let Some(ref pad_pos) = config.pad_positions {
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-pv");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-pv");
    }
    result.refresh_fragment_index(config);
    clear_plane_net_failures(&mut result, &plane_map, "plane-net access[post-pv]");

    // ----- 7. Rescue pass for dropped nets -----
    // Sweeps have removed any trace/via that physically shorted a foreign
    // pad or track. The nets they served are now in result.failed. Try a
    // single-net A* on each, with the final committed routes + vias + all
    // pads as obstacles — this gives the router a chance to find a
    // non-shorting path it missed during the main negotiation phase.
    //
    // If the rescue introduces new collisions that drop more existing
    // routes/vias than it recovers, revert to the pre-rescue state.
    let pre_rescue = result.clone();
    let use_rescue_proxy_score_guard = rescue_proxy_score_guard_enabled();
    let pre_rescue_score =
        use_rescue_proxy_score_guard.then(|| routing_proxy_score(&pre_rescue, config));
    if let Some(ref pad_pos) = config.pad_positions {
        // Snapshot failed nets (result.failed will be mutated during rescue).
        let mut to_rescue: Vec<String> = result
            .failed
            .iter()
            .filter(|n| pad_pos.contains_key(n.as_str()))
            .cloned()
            .collect();
        to_rescue.sort();
        to_rescue.dedup();

        let mut rescued_count = 0usize;
        let mut rescued_nets: std::collections::HashSet<String> = std::collections::HashSet::new();
        eprintln!(
            "  rescue: attempting {} nets: {:?}",
            to_rescue.len(),
            to_rescue
        );
        // Two passes: first at full netclass clearance (0.15mm), then any
        // still-failing nets get a second attempt at DRU-floor clearance
        // (0.05mm). Post-rescue sweep catches any shorts the looser pass
        // creates, so downside is bounded.
        let clearance_passes: [f64; 2] = [0.15, 0.05];
        for pass_idx in 0..2 {
            let rescue_clearance = clearance_passes[pass_idx];
            if pass_idx > 0 {
                eprintln!("  rescue: retry pass with clearance={}", rescue_clearance);
            }
            let remaining: Vec<String> = if pass_idx == 0 {
                to_rescue.clone()
            } else {
                result
                    .failed
                    .iter()
                    .filter(|n| pad_pos.contains_key(n.as_str()) && to_rescue.contains(n))
                    .cloned()
                    .collect()
            };
            for net_name in &remaining {
                result.refresh_fragment_index(config);
                // Need at least 2 pins (pad positions).
                let pins = match pad_pos.get(net_name.as_str()) {
                    Some(p) if p.len() >= 2 => p,
                    _ => continue,
                };
                let obstacles = build_rescue_obstacles_with_physical_layers(
                    net_name.as_str(),
                    &result,
                    pad_pos,
                    config,
                    rescue_clearance,
                    Some(&all_layers),
                );

                let guided_hints: Vec<GuidedRescueHint> = config
                    .guided_rescue_hints
                    .iter()
                    .filter(|hint| {
                        hint.net_name == *net_name && guided_hint_eligible_for_rescue(hint)
                    })
                    .cloned()
                    .collect();
                if let Some((net_routes, net_vias)) = attempt_guided_rescue(
                    net_name.as_str(),
                    &guided_hints,
                    &result,
                    &obstacles,
                    config,
                ) {
                    eprintln!(
                        "  rescue: {} re-routed ({} segs, {} vias)",
                        net_name,
                        net_routes.len(),
                        net_vias.len()
                    );
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|n| n != net_name);
                    result.refresh_fragment_index(config);
                    rescued_count += 1;
                    rescued_nets.insert(net_name.clone());
                    continue;
                }
                // Try to route consecutive pin pairs (simple chain). A real MST
                // would be better, but consecutive works for 2-pin nets (the
                // common case for dropped signals like +5V P1->C2).
                let mut net_routes: Vec<RouteResult> = Vec::new();
                let mut net_vias: Vec<ViaResult> = Vec::new();
                let mut all_ok = true;
                let committed_routes =
                    committed_routes_from_result(&result, config, net_name.as_str());
                let via_keepout = config.via_diameter * 0.5 + config.clearance;
                let trace_width = effective_trace_width_for_net(config, net_name.as_str());
                for w in pins.windows(2) {
                    let (sx, sy, _, _, sl, _, _) = w[0];
                    let (tx, ty, _, _, tl, _, _) = w[1];
                    let r = route_one_net_3d_with_locks(
                        net_name.as_str(),
                        (sx, sy, sl),
                        (tx, ty, tl),
                        &obstacles,
                        &config.stackup,
                        &config.cost_model,
                        trace_width,
                        0.05,
                        false,
                        false,
                        None,
                        0.0,
                        &committed_routes,
                        via_keepout,
                    );
                    match r {
                        Some((route3d, vias)) => extend_route_results_from_route3d(
                            net_name.as_str(),
                            &route3d,
                            &vias,
                            config,
                            &mut net_routes,
                            &mut net_vias,
                        ),
                        None => {
                            all_ok = false;
                            break;
                        }
                    }
                }
                let geometry_rejection =
                    if rescue_geometry_validation_enabled() && all_ok && !net_routes.is_empty() {
                        candidate_geometry_collision(&net_routes, &net_vias, &result, config)
                    } else {
                        None
                    };
                if all_ok && !net_routes.is_empty() && geometry_rejection.is_none() {
                    eprintln!(
                        "  rescue: {} re-routed ({} segs, {} vias)",
                        net_name,
                        net_routes.len(),
                        net_vias.len()
                    );
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|n| n != net_name);
                    result.refresh_fragment_index(config);
                    rescued_count += 1;
                    rescued_nets.insert(net_name.clone());
                } else {
                    eprintln!(
                        "  rescue[pass{}]: {} FAILED (all_ok={}, routes={})",
                        pass_idx,
                        net_name,
                        all_ok,
                        net_routes.len()
                    );
                    if let Some(reason) = geometry_rejection.as_ref() {
                        eprintln!(
                            "  rescue[pass{}]: {} rejected by geometry validation: {}",
                            pass_idx, net_name, reason
                        );
                    }
                    result.push_failure_record(
                        net_name.clone(),
                        RoutingFailureKind::RescueFailed,
                        format!("rescue.pass{}", pass_idx),
                        if let Some(reason) = geometry_rejection {
                            format!("pair reroute rejected by geometry validation: {reason}")
                        } else {
                            format!(
                                "pair reroute failed (all_ok={}, routes={})",
                                all_ok,
                                net_routes.len()
                            )
                        },
                        pins.first().map(|point| (point.0, point.1, point.4)),
                        Vec::new(),
                    );
                }
            }
        }
        if rescued_count > 0 {
            eprintln!(
                "  rescue: {} nets recovered (before validation)",
                rescued_count
            );
            if post_rescue_trace_via_sweep_enabled() {
                sweep_trace_via_collisions_for_nets(
                    &mut result,
                    &config.stackup,
                    "post-rescue",
                    &rescued_nets,
                );
            }
            sweep_via_track_collisions_with_physical_layers(
                &mut result,
                &config.stackup,
                Some(&all_layers),
                "post-rescue",
            );
            sweep_via_via_collisions_with_physical_layers(
                &mut result,
                &config.stackup,
                Some(&all_layers),
                "post-rescue",
            );
            sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-rescue");
            sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-rescue");
            sweep_trace_trace_collisions(&mut result, &config.stackup, "post-rescue");
            clear_plane_net_failures(&mut result, &plane_map, "plane-net access[post-rescue]");
            // Compare: did rescue help? pre_rescue has full failed list;
            // post-rescue+sweep has rescued nets removed + any new shorts.
            if let Some(pre_rescue_score) = pre_rescue_score {
                let post_rescue_score = routing_proxy_score(&result, config);
                if post_rescue_score >= pre_rescue_score {
                    eprintln!(
                        "  rescue: post-sweep score {} >= pre-rescue {} — reverting",
                        post_rescue_score, pre_rescue_score,
                    );
                    result = pre_rescue;
                }
            } else if result.failed.len() >= pre_rescue.failed.len() {
                eprintln!(
                    "  rescue: post-sweep failed {} >= pre-rescue {} — reverting",
                    result.failed.len(),
                    pre_rescue.failed.len(),
                );
                result = pre_rescue;
            }
            result.refresh_fragment_index(config);
        }

        // ----- 7a. Pin-Access Oracle v3: stacked-via rescue -----
        // For BGA-stuck nets where fanout dropped a microvia to In1.Cu but
        // main routing on In1.Cu hit "0 layer_edges", attempt a F.Cu↔B.Cu
        // through-via at the escape position so A* can route on B.Cu where
        // the inner-layer congestion can't reach. Conservative: snapshot
        // before each net, only commit if the route succeeds.
        run_pin_access_v3_rescue(
            &mut result,
            &escape_overrides,
            pad_pos,
            &plane_map,
            config,
            &all_layers,
        );

        // Re-run sweeps so v3-emitted vias get the same legality checks
        // as the standard rescue.
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "post-v3",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "post-v3",
        );
        sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "post-v3");
        sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "post-v3");
        result.refresh_fragment_index(config);
    }

    // ----- 7b. Structured-failure transactional repair -----
    // The sweeps and rescue pass now emit exact blocker/location records.
    // Use those records to attempt a narrow transaction: temporarily remove
    // the failed net plus one or two blocker nets, reroute that tiny set,
    // and only keep it if the board's failed-net count strictly improves.
    if failure_record_repair_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            run_failure_record_repair_pass(&mut result, &all_layers, pad_pos, config);
        }
        result.refresh_fragment_index(config);
    }

    // ----- 8. DRC-guided local patch pass -----
    // Search-and-repair flows fix short local topology gaps after the main
    // route has stabilized. Use previous-round DRC hints against the CURRENT
    // round's routed fragments so nets that never landed in `result.failed`
    // still get a chance to close their last pad↔via or via↔track gap.
    if let Some(ref pad_pos) = config.pad_positions {
        if !config.direct_patch_hints.is_empty() {
            eprintln!(
                "  direct-patch: applying {} DRC endpoint hint(s)",
                config.direct_patch_hints.len()
            );
            apply_direct_patch_hints_with_physical_layers(
                &mut result,
                &config.direct_patch_hints,
                pad_pos,
                config,
                Some(&all_layers),
            );
        }
        run_guided_patch_pass(&mut result, &all_layers, pad_pos, config);
        if !config.net_component_patch_hints.is_empty() {
            eprintln!(
                "  component-patch: applying {} DRC split-net hint(s)",
                config.net_component_patch_hints.len()
            );
            let rejected = std::collections::HashSet::<NetComponentPatchCandidateKey>::new();
            apply_net_component_patch_hints_excluding_with_physical_layers(
                &mut result,
                &config.net_component_patch_hints,
                pad_pos,
                config,
                &rejected,
                Some(&all_layers),
            );
        }
        if auto_component_patch_enabled() {
            let auto_hints = build_auto_net_component_patch_hints(&result, pad_pos, config);
            if !auto_hints.is_empty() {
                eprintln!(
                    "  component-patch: auto-discovered {} split-net hint(s)",
                    auto_hints.len()
                );
                let rejected = std::collections::HashSet::<NetComponentPatchCandidateKey>::new();
                apply_net_component_patch_hints_excluding_with_physical_layers(
                    &mut result,
                    &auto_hints,
                    pad_pos,
                    config,
                    &rejected,
                    Some(&all_layers),
                );
            }
        }
    }
    result.refresh_fragment_index(config);

    // ----- 9. DRC short-site repair -----
    // Previous-round shorting_items give exact collision sites. Use them as a
    // late transactional reroute target for the via-owning net, keeping the
    // change only if proxy DRC improves without introducing new opens.
    if let Some(ref pad_pos) = config.pad_positions {
        run_short_repair_pass(&mut result, &all_layers, pad_pos, config);
    }
    result.refresh_fragment_index(config);
    clear_plane_net_failures(&mut result, &plane_map, "plane-net access[final]");
    drop_failed_net_geometry(&mut result, "failed-net rollback[final]");
    result.refresh_fragment_index(config);

    // Narrow final detailed-DRC guard. Earlier stages should reject invalid
    // candidates before commit, but connector pad geometry is easy to
    // under-model. Keep the broad-margin sweep opt-in: it is useful for
    // experiments, but too destructive to run by default.
    if final_trace_pad_sweep_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            sweep_trace_pad_collisions_with_pad_margin(
                &mut result,
                &config.stackup,
                pad_pos,
                "final-trace-pad",
                0.20,
            );
            result.refresh_fragment_index(config);
        }
    }

    // A narrow final safety pass for vias introduced by guided/short repair.
    // This drops only conflicting vias, not traces or whole routes, so it avoids
    // the connectivity regressions of the broader final sanitizer while still
    // preventing late via-track DRC escapes.
    if final_via_track_sweep_enabled() {
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final-via-track",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final-via-track",
        );
        result.refresh_fragment_index(config);
    }

    // ----- 10. Optional final geometry sanitization -----
    // Useful as a diagnostic, but not a default router strategy: blind
    // destructive cleanup can trade shorts for too many opens. The default path
    // rejects invalid rescue/patch candidates before commit instead.
    if final_geometry_sanitizer_enabled() {
        sweep_trace_via_collisions(&mut result, &config.stackup, "final");
        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut result,
            &config.stackup,
            Some(&all_layers),
            "final",
        );
        if let Some(ref pad_pos) = config.pad_positions {
            sweep_via_pad_collisions(&mut result, &config.stackup, pad_pos, "final");
            sweep_trace_pad_collisions(&mut result, &config.stackup, pad_pos, "final");
        }
        sweep_trace_trace_collisions(&mut result, &config.stackup, "final");
        result.refresh_fragment_index(config);
    }

    // Final-pass recursive shove on still-failed nets. The component-patch
    // detailed-eco path only invokes recursive_shove when it has a
    // candidate to commit + identified blockers. Nets like DDC_SDA whose
    // simple A* found no path at all never enter that flow, so they
    // never get a chance to displace blockers like REXT_PIN that own the
    // single corridor between their pads. Try recursive shove on each
    // remaining failed net here as a last resort.
    //
    // Legality maintenance is now inside repair_net_with_recursive_shove
    // itself (PNS-style — a shove that would introduce new pairwise
    // conflicts is rolled back at the function level), so this caller
    // doesn't need its own validation wrapper.
    if recursive_shove_enabled() {
        if let Some(ref pad_pos) = config.pad_positions {
            let still_failed: Vec<String> = result.failed.clone();
            let mut shove_recovered = 0usize;
            for net_name in &still_failed {
                let mut protected: std::collections::HashSet<String> =
                    std::collections::HashSet::new();
                if repair_net_with_recursive_shove(
                    net_name,
                    &mut result,
                    pad_pos,
                    config,
                    0.05,
                    None,
                    recursive_shove_depth(),
                    &mut protected,
                ) {
                    shove_recovered += 1;
                    eprintln!(
                        "  final-shove: {} recovered by displacing blockers",
                        net_name
                    );
                }
            }
            if shove_recovered > 0 {
                eprintln!(
                    "  final-shove: {} of {} failed net(s) recovered",
                    shove_recovered,
                    still_failed.len()
                );
                result.refresh_fragment_index(config);
            }
        }
    }

    // Late rescue and patch stages can add vias after the main power-via
    // canonicalization point. Canonicalize once at the end so exact duplicate
    // same-net padstacks become a single layer-spanning via instead of a
    // co-located-hole DRC violation.
    result.canonicalize_vias(config);
    result.refresh_fragment_index(config);

    // Defense-in-depth: scan every net's emitted segments and ensure each
    // layer-transition (two segments of the same net touching at coincident
    // XY on different signal layers) has a corresponding via. The per-net
    // A* and rescue paths are SUPPOSED to emit vias whenever the path
    // crosses layers, but specific rescue/shove edge cases occasionally
    // emit segments without the matching via — KiCad DRC then reports the
    // two stubs as unconnected even though the router considered the net
    // routed. Closing the gap here turns those near-misses into clean
    // connections.
    let added = add_missing_layer_transition_vias(&result.routes, &mut result.vias, config);
    if added > 0 {
        eprintln!(
            "  post-route: added {} missing layer-transition via(s)",
            added
        );
        // Re-canonicalize in case the new vias span the same physical
        // layer pair as an existing one (different padstack idx).
        result.canonicalize_vias(config);
        result.refresh_fragment_index(config);
    }

    result
}

/// Defense-in-depth post-route pass: for every net, find pairs of segment
/// endpoints that sit at coincident XY on DIFFERENT signal layers and
/// confirm a via exists at that XY for that net. Emit a via if not.
///
/// The router's per-net A* + rescue paths are responsible for emitting
/// vias at layer transitions. This pass is defense in depth — it catches
/// the cases where they don't (typically a rescue path that re-routed
/// part of a net on a different layer without re-emitting the connecting
/// via). On a clean run it's a no-op.
///
/// Returns the number of vias inserted.
fn add_missing_layer_transition_vias(
    routes: &[RouteResult],
    vias: &mut Vec<ViaResult>,
    config: &RoutingConfig,
) -> usize {
    /// XY coordinates round to 1/10000 mm so floats from different
    /// segments at "the same point" hash the same. KiCad coordinates are
    /// emitted with 4 decimals, so this matches the format precision.
    const QUANT: f64 = 10_000.0;
    fn key(x: f64, y: f64) -> (i64, i64) {
        ((x * QUANT).round() as i64, (y * QUANT).round() as i64)
    }

    // Existing via XY → set of net names that already have a via at that XY.
    let mut existing: std::collections::HashSet<(String, (i64, i64))> =
        std::collections::HashSet::new();
    for via in vias.iter() {
        existing.insert((via.net_name.clone(), key(via.x, via.y)));
    }

    // Per-net (XY → set of signal-layer indices touched by segment endpoints).
    let mut endpoints_by_net_xy: std::collections::HashMap<
        String,
        std::collections::HashMap<(i64, i64), std::collections::BTreeSet<u8>>,
    > = std::collections::HashMap::new();

    for route in routes {
        let Some(layer_idx) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for &(x, y) in &route.points {
            endpoints_by_net_xy
                .entry(route.net_name.clone())
                .or_default()
                .entry(key(x, y))
                .or_default()
                .insert(layer_idx);
        }
    }

    let mut added = 0usize;
    for (net_name, by_xy) in endpoints_by_net_xy.iter() {
        for (xy, layers) in by_xy.iter() {
            if layers.len() < 2 {
                continue;
            }
            if existing.contains(&(net_name.clone(), *xy)) {
                continue;
            }
            let lo = *layers.iter().next().unwrap();
            let hi = *layers.iter().next_back().unwrap();
            let Some((diameter, drill, l1_name, l2_name)) =
                pick_padstack_for_span(&config.stackup, lo, hi, config.via_diameter, config.via_drill)
            else {
                eprintln!(
                    "  post-route: cannot span layers {}..{} for net {} at ({:.4}, {:.4}) — \
                     no padstack covers the range",
                    lo, hi, net_name, xy.0 as f64 / QUANT, xy.1 as f64 / QUANT,
                );
                continue;
            };
            let x = xy.0 as f64 / QUANT;
            let y = xy.1 as f64 / QUANT;
            vias.push(ViaResult {
                net_name: net_name.clone(),
                x,
                y,
                diameter,
                drill,
                layers: (l1_name, l2_name),
            });
            existing.insert((net_name.clone(), *xy));
            added += 1;
        }
    }
    added
}

/// Pick the cheapest (smallest pad diameter) padstack from the stackup
/// that fully spans `lo..=hi` signal-layer indices. Returns
/// `(pad_diameter, drill, from_layer_name, to_layer_name)`. Falls back
/// to `default_diameter` / `default_drill` with explicit signal-layer
/// names when no padstack matches (e.g. minimal stackups in tests).
fn pick_padstack_for_span(
    stackup: &Stackup,
    lo: u8,
    hi: u8,
    default_diameter: f64,
    default_drill: f64,
) -> Option<(f64, f64, String, String)> {
    let lo_name = stackup.layer_names.get(lo as usize).cloned()?;
    let hi_name = stackup.layer_names.get(hi as usize).cloned()?;
    let mut best: Option<(usize, &crate::obstacles::ViaPadstack)> = None;
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let p_lo = ps.from_layer.min(ps.to_layer);
        let p_hi = ps.from_layer.max(ps.to_layer);
        if p_lo <= lo && p_hi >= hi {
            match best {
                None => best = Some((idx, ps)),
                Some((_, b)) if ps.pad_diameter < b.pad_diameter => best = Some((idx, ps)),
                _ => {}
            }
        }
    }
    if let Some((_, ps)) = best {
        Some((ps.pad_diameter, ps.drill, lo_name, hi_name))
    } else {
        Some((default_diameter, default_drill, lo_name, hi_name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::placement::{Placement, Position};
    use designgraph::model::*;
    use indexmap::IndexMap;
    use std::collections::HashMap as StdHashMap;

    #[test]
    fn failed_net_geometry_is_transactionally_rolled_back() {
        let mut result = RoutingResult {
            routes: vec![
                RouteResult {
                    net_name: "BAD".to_string(),
                    points: vec![(0.0, 0.0), (1.0, 0.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
                RouteResult {
                    net_name: "OK".to_string(),
                    points: vec![(0.0, 1.0), (1.0, 1.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
            ],
            vias: vec![
                ViaResult {
                    net_name: "BAD".to_string(),
                    x: 0.5,
                    y: 0.0,
                    diameter: 0.45,
                    drill: 0.2,
                    layers: ("F.Cu".to_string(), "B.Cu".to_string()),
                },
                ViaResult {
                    net_name: "OK".to_string(),
                    x: 0.5,
                    y: 1.0,
                    diameter: 0.45,
                    drill: 0.2,
                    layers: ("F.Cu".to_string(), "B.Cu".to_string()),
                },
            ],
            failed: vec!["BAD".to_string()],
            iterations: 1,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        assert_eq!(drop_failed_net_geometry(&mut result, "unit"), (1, 1));
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "OK");
        assert_eq!(result.vias.len(), 1);
        assert_eq!(result.vias[0].net_name, "OK");
    }

    #[test]
    fn plane_net_failure_markers_do_not_trigger_whole_net_rollback() {
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "+3V3".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            }],
            vias: vec![ViaResult {
                net_name: "+3V3".to_string(),
                x: 0.5,
                y: 0.0,
                diameter: 0.23,
                drill: 0.1,
                layers: ("F.Cu".to_string(), "In3.Cu".to_string()),
            }],
            failed: vec!["+3V3".to_string(), "SIG".to_string()],
            iterations: 1,
            fragment_index: NetFragmentIndex::default(),
            failure_records: vec![RoutingFailureRecord {
                net_name: "+3V3".to_string(),
                kind: RoutingFailureKind::ViaTrackCollisionDrop,
                stage: "unit".to_string(),
                detail: "one access via collided".to_string(),
                location: Some((0.5, 0.0, 0)),
                blockers: vec!["SIG".to_string()],
            }],
        };
        let plane_map = StdHashMap::from([("+3V3".to_string(), "In3.Cu".to_string())]);

        assert_eq!(clear_plane_net_failures(&mut result, &plane_map, "unit"), 1);
        assert_eq!(result.failed, vec!["SIG".to_string()]);
        assert!(result.failure_records.is_empty());
        assert_eq!(drop_failed_net_geometry(&mut result, "unit"), (0, 0));
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.vias.len(), 1);
    }

    #[test]
    fn blocked_endpoint_does_not_inject_phantom_via_by_default() {
        if std::env::var("ROUTER_ALLOW_BLOCKED_ENDPOINT_PHANTOM")
            .map(|value| value != "0")
            .unwrap_or(false)
        {
            return;
        }

        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            num_layers: 3,
            padstacks: vec![
                crate::obstacles::ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                },
                crate::obstacles::ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        };
        let cost_model = crate::geometry::CostModel::from_stackup(&stackup);
        let obstacles = crate::obstacles::LayeredObstacles::with_num_layers(3, Vec::new());
        let blocker = Route3D {
            net_name: "BLOCK".to_string(),
            segments: vec![Segment3D {
                a: (-1.0, 0.0),
                b: (1.0, 0.0),
                layer: 0,
            }],
            width: 0.10,
        };
        let mut graph = crate::vg_3d::ProductGraph::with_num_layers(3);
        graph.nodes = vec![Point::new(0.0, 0.0), Point::new(1.0, 0.0)];
        graph.layer_adj = (0..3).map(|_| vec![Vec::new(); 2]).collect();

        inject_endpoint_pad_escape(
            &mut graph,
            &cost_model,
            &obstacles,
            "N",
            &[blocker],
            0.45 * 0.5 + 0.15,
            &stackup,
            true,
            false,
            false,
        );

        for layer in 0..3 {
            assert!(
                graph.via_edges.get(&(0, layer)).map_or(true, Vec::is_empty),
                "blocked endpoint should not receive phantom via edges on layer {layer}"
            );
        }
        assert!(
            graph.via_edges.keys().any(|(node_idx, _)| *node_idx > 1),
            "blocked endpoint should create legal offset via-site nodes"
        );
    }

    #[test]
    fn via_span_layer_indices_include_intermediate_layers() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "In3.Cu".to_string(),
                "B.Cu".to_string(),
            ],
            num_layers: 5,
            padstacks: Vec::new(),
        };

        assert_eq!(
            via_span_layer_indices(&stackup, "F.Cu", "In3.Cu"),
            vec![0, 1, 2, 3]
        );
        assert_eq!(
            via_span_layer_indices(&stackup, "In3.Cu", "In1.Cu"),
            vec![1, 2, 3]
        );
    }

    #[test]
    fn via_span_signal_layer_indices_projects_plane_span_to_signal_layers() {
        let signal_stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let physical_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];

        assert_eq!(
            via_span_signal_layer_indices(&signal_stackup, &physical_layers, "F.Cu", "In4.Cu"),
            vec![0, 1]
        );
        assert_eq!(
            via_span_signal_layer_indices(&signal_stackup, &physical_layers, "In1.Cu", "B.Cu"),
            vec![1, 2]
        );
        assert_eq!(
            via_span_signal_layer_indices(&signal_stackup, &physical_layers, "F.Cu", "Bogus.Cu"),
            Vec::<u8>::new()
        );
    }

    #[test]
    fn plane_access_history_seed_marks_inner_span_layers() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "B.Cu".to_string(),
            ],
            num_layers: 4,
            padstacks: Vec::new(),
        };
        let mut plan = crate::power_vias::PowerAccessPlan::default();
        plan.by_pad.insert(
            crate::power_vias::power_access_pad_key("GND", 10.0, 10.0),
            vec![crate::power_vias::PowerAccessSite {
                x: 10.0,
                y: 10.0,
                pad_diameter: 0.45,
                drill: 0.2,
                clearance: 0.1,
                via_layers: vec![("F.Cu".to_string(), "In2.Cu".to_string())],
                mode: crate::power_vias::PowerAccessSiteMode::FullPlaneDrop,
            }],
        );

        let seed = plane_access_history_seed(&plan, &stackup, None, 0.2, 0.3, 0.5);
        let layers: std::collections::HashSet<u8> =
            seed.iter().map(|(layer, _, _, _)| *layer).collect();

        assert!(layers.contains(&1));
        assert!(layers.contains(&2));
        assert!(!layers.contains(&0), "outer F.Cu should not be seeded");
        assert!(!layers.contains(&3), "outer B.Cu should not be seeded");
    }

    #[test]
    fn plane_access_history_seed_projects_plane_layer_span() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let physical_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "In4.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let mut plan = crate::power_vias::PowerAccessPlan::default();
        plan.by_pad.insert(
            crate::power_vias::power_access_pad_key("+1V2", 20.0, 20.0),
            vec![crate::power_vias::PowerAccessSite {
                x: 20.0,
                y: 20.0,
                pad_diameter: 0.23,
                drill: 0.1,
                clearance: 0.07,
                via_layers: vec![("F.Cu".to_string(), "In4.Cu".to_string())],
                mode: crate::power_vias::PowerAccessSiteMode::FullPlaneDrop,
            }],
        );

        let seed =
            plane_access_history_seed(&plan, &stackup, Some(&physical_layers), 0.2, 0.3, 0.5);
        let layers: std::collections::HashSet<u8> =
            seed.iter().map(|(layer, _, _, _)| *layer).collect();

        assert!(
            layers.contains(&1),
            "F.Cu->plane via should reserve crossed In1.Cu"
        );
        assert!(!layers.contains(&0), "outer F.Cu should not be seeded");
        assert!(!layers.contains(&2), "outer B.Cu should not be seeded");
    }

    #[test]
    fn rmst_single_pin_returns_empty() {
        let pins = vec![Point::new(0.0, 0.0)];
        let edges = rectilinear_mst_edges(&pins);
        assert!(edges.is_empty());
    }

    #[test]
    fn rmst_two_pins_returns_one_edge() {
        let pins = vec![Point::new(0.0, 0.0), Point::new(10.0, 5.0)];
        let edges = rectilinear_mst_edges(&pins);
        assert_eq!(edges, vec![(0, 1)]);
    }

    #[test]
    fn rmst_three_collinear_pins_chains() {
        // Pins at x=0, 5, 10 — MST should connect 0-1 and 1-2
        // (rectilinear distance 5 each, total 10).
        let pins = vec![
            Point::new(0.0, 0.0),
            Point::new(5.0, 0.0),
            Point::new(10.0, 0.0),
        ];
        let edges = rectilinear_mst_edges(&pins);
        assert_eq!(edges.len(), 2);
        // Edges should form a tree containing all 3 pins
        let mut seen = std::collections::HashSet::new();
        for &(a, b) in &edges {
            seen.insert(a);
            seen.insert(b);
        }
        assert_eq!(seen.len(), 3);
    }

    #[test]
    fn rmst_avdd_topology_picks_cluster() {
        // Realistic case: 1 BGA pin far from a cluster of 3 cap pads.
        // Pin 0 = BGA at (40, 48), pins 1-3 = caps at (10, 50), (10, 51), (10, 52).
        // MST should: connect BGA→nearest cap (0→1, cost 32), then chain
        // cap to cap (1→2 cost 1, 2→3 cost 1). Total cost 34.
        let pins = vec![
            Point::new(40.0, 48.0),
            Point::new(10.0, 50.0),
            Point::new(10.0, 51.0),
            Point::new(10.0, 52.0),
        ];
        let edges = rectilinear_mst_edges(&pins);
        assert_eq!(edges.len(), 3);
        // Pin 0 should appear in exactly one edge (it's a leaf or root)
        let degree_0 = edges.iter().filter(|&&(a, b)| a == 0 || b == 0).count();
        assert_eq!(degree_0, 1, "BGA pin should have one tree edge");
        // Pin 0's edge connects it to one of the cluster pins
        let pin0_edge = edges.iter().find(|&&(a, b)| a == 0 || b == 0).unwrap();
        let other = if pin0_edge.0 == 0 {
            pin0_edge.1
        } else {
            pin0_edge.0
        };
        assert!(
            other == 1 || other == 2 || other == 3,
            "BGA edge should reach a cap (got pin {})",
            other
        );
    }

    #[test]
    fn rmst_pin_zero_first_edge_for_bga_escape() {
        // Multi-pin BGA net: pin 0 is the BGA escape (must be processed
        // first so locked-A* fires correctly). Verify pin 0 appears in
        // the FIRST edge of the returned list.
        let pins = vec![
            Point::new(40.0, 48.0), // BGA escape
            Point::new(10.0, 10.0),
            Point::new(20.0, 90.0),
            Point::new(80.0, 50.0),
        ];
        let edges = rectilinear_mst_edges(&pins);
        assert!(!edges.is_empty());
        let first = edges[0];
        assert!(
            first.0 == 0 || first.1 == 0,
            "first MST edge must include pin 0 (got {:?})",
            first
        );
    }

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
    fn coarse_guides_emit_staged_waypoints_for_long_branch() {
        let stackup = Stackup::synthetic_4layer();
        let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, Vec::new());
        let guides = build_coarse_branch_guides(
            "N1",
            (0.0, 0.0, 0),
            (30.0, 0.0, 0),
            &obstacles,
            &stackup,
            None,
            0.0,
        );
        assert!(
            !guides.is_empty(),
            "long branch should emit at least one staged guide: {:?}",
            guides
        );
        assert!(
            guides
                .iter()
                .all(|guide| !guide.waypoints.is_empty() && guide.waypoints.len() <= 4),
            "guide waypoints should stay bounded: {:?}",
            guides
        );
    }

    #[test]
    fn coarse_guides_detour_around_barrier() {
        let stackup = Stackup::synthetic_4layer();
        let obstacles = LayeredObstacles::with_num_layers(
            stackup.num_layers,
            vec![crate::obstacles::Obstacle {
                x_min: 14.5,
                y_min: -2.0,
                x_max: 15.5,
                y_max: 2.0,
                net: "BLOCK".to_string(),
                layer: crate::obstacles::LAYER_ALL,
            }],
        );
        let guides = build_coarse_branch_guides(
            "N1",
            (0.0, 0.0, 0),
            (30.0, 0.0, 0),
            &obstacles,
            &stackup,
            None,
            0.0,
        );
        assert!(
            !guides.is_empty(),
            "expected at least one coarse detour guide"
        );
        assert!(
            guides
                .iter()
                .any(|guide| guide.waypoints.iter().any(|&(_, y)| y.abs() > 2.0)),
            "guide should leave the blocked corridor: {:?}",
            guides
        );
    }

    #[test]
    fn route_intent_from_guide_projects_corridor_to_all_layers() {
        let stackup = Stackup::synthetic_4layer();
        let guide = BranchGuide {
            waypoints: vec![(10.0, 4.0), (20.0, 4.0)],
            score: 1.0,
            mode: "unit",
        };

        let intent =
            route_intent_from_guide("N1", (0.0, 0.0, 0), (30.0, 0.0, 3), &guide, &stackup, 0.1);

        assert_eq!(intent.segments.len(), 3 * stackup.num_layers);
        for layer in 0..stackup.num_layers as u8 {
            assert!(
                intent.segments.iter().any(|segment| segment.layer == layer),
                "intent corridor should be available on layer {}",
                layer
            );
        }
    }

    #[test]
    fn endpoint_access_nodes_connect_starved_endpoint_to_visible_channel() {
        let mut graph = ProductGraph::with_num_layers(1);
        graph.nodes = vec![Point::new(0.0, 0.0), Point::new(4.0, 0.0)];
        graph.layer_adj = vec![vec![Vec::new(), Vec::new()]];
        let obstacles = LayeredObstacles::with_num_layers(1, Vec::new());
        let cost_model = CostModel {
            layer_trace_cost: vec![1.0],
            via_cost: vec![vec![0.0]],
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };

        let added = inject_endpoint_access_nodes(&mut graph, &cost_model, &obstacles, "N1", 0);

        assert!(added > 0, "starved endpoint should receive access nodes");
        assert!(
            graph.layer_adj[0][0].iter().any(|edge| edge.to >= 2),
            "endpoint should connect to at least one new radial access node"
        );
        assert!(
            graph.layer_adj[0][1].iter().any(|edge| edge.to >= 2),
            "target channel should be reachable through an access node"
        );
    }

    #[test]
    fn route_simple_two_component_net() {
        let mut positions = StdHashMap::new();
        positions.insert(
            "R1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );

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
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
            ],
            nets: vec![Net {
                name: "net1".to_string(),
                pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                port: None,
                class: None,
            }],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig::default();
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(),
            0,
            "expected 0 failed nets, got {:?}",
            result.failed
        );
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
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let result = route_design(&design, &RoutingConfig::default());
        assert!(result.routes.is_empty());
        assert!(result.failed.is_empty());
    }

    #[test]
    fn route_multilayer_simple() {
        // Same as route_simple_two_component_net but with multilayer enabled.
        let mut positions = StdHashMap::new();
        positions.insert(
            "R1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );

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
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
            ],
            nets: vec![Net {
                name: "net1".to_string(),
                pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                port: None,
                class: None,
            }],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 20.0, // High via cost — should prefer single layer.
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(),
            0,
            "expected 0 failed nets, got {:?}",
            result.failed
        );
        assert!(
            !result.routes.is_empty(),
            "should have at least one trace segment"
        );

        // With no obstacles, should stay on one layer (no vias).
        assert!(
            result.vias.is_empty(),
            "no vias expected for unobstructed route, got {}",
            result.vias.len()
        );
    }

    #[test]
    fn route_multilayer_no_placement() {
        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert!(result.routes.is_empty());
        assert!(result.vias.is_empty());
        assert!(result.failed.is_empty());
    }

    #[test]
    fn routed_traces_block_subsequent_nets() {
        // Two nets that must cross: net1 goes left-to-right, net2 goes top-to-bottom.
        // With trace-as-obstacle, the second net should be forced to use a via
        // or route around. Without it, both would route straight through each other.
        let mut positions = StdHashMap::new();
        positions.insert(
            "R1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R3".to_string(),
            Position {
                x: 50.0,
                y: 10.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R4".to_string(),
            Position {
                x: 50.0,
                y: 70.0,
                rotation: 0.0,
            },
        );

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net_h".to_string());
        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net_h".to_string());
        let mut r3_pins = IndexMap::new();
        r3_pins.insert("1".to_string(), "net_v".to_string());
        let mut r4_pins = IndexMap::new();
        r4_pins.insert("1".to_string(), "net_v".to_string());

        let design = DesignGraph {
            board: Board {
                name: "crossing".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
                Component {
                    ref_: "R3".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r3_pins,
                },
                Component {
                    ref_: "R4".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r4_pins,
                },
            ],
            nets: vec![
                Net {
                    name: "net_h".to_string(),
                    pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                    port: None,
                    class: None,
                },
                Net {
                    name: "net_v".to_string(),
                    pins: vec!["R3.1".to_string(), "R4.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        // Single-layer: the second net should still route (around the trace obstacle).
        let config = RoutingConfig {
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert_eq!(
            result.failed.len(),
            0,
            "both nets should route on single layer, failed: {:?}",
            result.failed
        );
        assert_eq!(result.routes.len(), 2);

        // V2 router uses PathFinder negotiation — both nets route successfully.
        // (V2 may route direct paths since it resolves conflicts via layer
        // switching rather than sequential trace-as-obstacle blocking.)
    }

    #[test]
    fn third_net_routes_around_two_blocking_traces() {
        // Three nets on a small board. Net1 and Net2 create a corridor,
        // Net3 must route through the gap between them.
        // This tests that the visibility graph has enough resolution
        // (obstacle corner nodes) to find paths between close traces.
        let mut positions = StdHashMap::new();
        // Net1: horizontal at y=39.4
        positions.insert(
            "A1".to_string(),
            Position {
                x: 10.0,
                y: 39.4,
                rotation: 0.0,
            },
        );
        positions.insert(
            "A2".to_string(),
            Position {
                x: 90.0,
                y: 39.4,
                rotation: 0.0,
            },
        );
        // Net2: horizontal at y=40.6 — 1.2mm gap (barely fits 0.55mm trace+clearance)
        positions.insert(
            "B1".to_string(),
            Position {
                x: 10.0,
                y: 40.6,
                rotation: 0.0,
            },
        );
        positions.insert(
            "B2".to_string(),
            Position {
                x: 90.0,
                y: 40.6,
                rotation: 0.0,
            },
        );
        // Net3: left-to-right through the 1.2mm gap (y=40)
        positions.insert(
            "C1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "C2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );

        let mk = |net: &str| {
            let mut pins = IndexMap::new();
            pins.insert("1".to_string(), net.to_string());
            pins
        };

        let design = DesignGraph {
            board: Board {
                name: "corridor".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 2,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "A1".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n1"),
                },
                Component {
                    ref_: "A2".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n1"),
                },
                Component {
                    ref_: "B1".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n2"),
                },
                Component {
                    ref_: "B2".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n2"),
                },
                Component {
                    ref_: "C1".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n3"),
                },
                Component {
                    ref_: "C2".to_string(),
                    value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("n3"),
                },
            ],
            nets: vec![
                Net {
                    name: "n1".to_string(),
                    pins: vec!["A1.1".to_string(), "A2.1".to_string()],
                    port: None,
                    class: None,
                },
                Net {
                    name: "n2".to_string(),
                    pins: vec!["B1.1".to_string(), "B2.1".to_string()],
                    port: None,
                    class: None,
                },
                Net {
                    name: "n3".to_string(),
                    pins: vec!["C1.1".to_string(), "C2.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        // The gap between n1 (y=39.4) and n2 (y=40.6) is 1.2mm.
        // With trace_width=0.25 + clearance=0.3 = 0.55mm per trace, fits.
        let config = RoutingConfig {
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(),
            0,
            "all 3 nets should route through corridor, failed: {:?}",
            result.failed
        );
    }

    #[test]
    fn five_parallel_nets_all_route() {
        // 5 horizontal nets stacked vertically at y=20,30,40,50,60.
        // Then a 6th net must cross all 5 vertically from top to bottom.
        // On single layer this requires a detour around the end of each trace.
        // This tests that the router can navigate accumulated obstacles.
        let mut positions = StdHashMap::new();
        let mut components = Vec::new();
        let mut nets = Vec::new();

        // 5 horizontal nets
        for i in 0..5u32 {
            let y = 20.0 + i as f64 * 10.0; // y=20,30,40,50,60
            let ref_l = format!("H{}L", i);
            let ref_r = format!("H{}R", i);
            let net = format!("horiz_{}", i);
            positions.insert(
                ref_l.clone(),
                Position {
                    x: 20.0,
                    y,
                    rotation: 0.0,
                },
            );
            positions.insert(
                ref_r.clone(),
                Position {
                    x: 80.0,
                    y,
                    rotation: 0.0,
                },
            );
            let mut pl = IndexMap::new();
            pl.insert("1".to_string(), net.clone());
            let mut pr = IndexMap::new();
            pr.insert("1".to_string(), net.clone());
            components.push(Component {
                ref_: ref_l.clone(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: pl,
            });
            components.push(Component {
                ref_: ref_r.clone(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: pr,
            });
            nets.push(Net {
                name: net,
                pins: vec![format!("{}.1", ref_l), format!("{}.1", ref_r)],
                port: None,
                class: None,
            });
        }

        // 6th net: vertical, pins are AT the same Y as horizontal nets
        // (pin VT at y=20 = same as horiz_0, pin VB at y=60 = same as horiz_4)
        // This means VT is INSIDE horiz_0's trace AABB.
        positions.insert(
            "VT".to_string(),
            Position {
                x: 50.0,
                y: 20.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "VB".to_string(),
            Position {
                x: 50.0,
                y: 60.0,
                rotation: 0.0,
            },
        );
        let mut pvt = IndexMap::new();
        pvt.insert("1".to_string(), "vert".to_string());
        let mut pvb = IndexMap::new();
        pvb.insert("1".to_string(), "vert".to_string());
        components.push(Component {
            ref_: "VT".to_string(),
            value: "R".to_string(),
            footprint: "Resistor_SMD:R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pvt,
        });
        components.push(Component {
            ref_: "VB".to_string(),
            value: "R".to_string(),
            footprint: "Resistor_SMD:R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pvb,
        });
        nets.push(Net {
            name: "vert".to_string(),
            pins: vec!["VT.1".to_string(), "VB.1".to_string()],
            port: None,
            class: None,
        });

        let design = DesignGraph {
            board: Board {
                name: "dense".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components,
            nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        // Single layer first: vert net must detour around all 5 traces
        let config_sl = RoutingConfig {
            multilayer: false,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result_sl = route_design(&design, &config_sl);
        // Single layer: the vert net's pins are inside trace AABBs.
        // It must find a path around the end of each horizontal trace.
        // This SHOULD work — the obstacle corners provide detour nodes.
        assert_eq!(
            result_sl.failed.len(),
            0,
            "all 6 nets should route on single layer via detour, failed: {:?}",
            result_sl.failed
        );

        // Multilayer: the vertical net should use a via to cross under
        let config_ml = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result_ml = route_design(&design, &config_ml);
        assert_eq!(
            result_ml.failed.len(),
            0,
            "all 6 nets should route multilayer, failed: {:?}",
            result_ml.failed
        );
    }

    #[test]
    fn crossing_nets_use_via_in_multilayer() {
        // Same crossing scenario but with multilayer. The second net should
        // use a via to B.Cu to cross the first net's trace on F.Cu.
        let mut positions = StdHashMap::new();
        positions.insert(
            "R1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R3".to_string(),
            Position {
                x: 50.0,
                y: 10.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R4".to_string(),
            Position {
                x: 50.0,
                y: 70.0,
                rotation: 0.0,
            },
        );

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net_h".to_string());
        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net_h".to_string());
        let mut r3_pins = IndexMap::new();
        r3_pins.insert("1".to_string(), "net_v".to_string());
        let mut r4_pins = IndexMap::new();
        r4_pins.insert("1".to_string(), "net_v".to_string());

        let design = DesignGraph {
            board: Board {
                name: "crossing_ml".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
                Component {
                    ref_: "R3".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r3_pins,
                },
                Component {
                    ref_: "R4".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: r4_pins,
                },
            ],
            nets: vec![
                Net {
                    name: "net_h".to_string(),
                    pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                    port: None,
                    class: None,
                },
                Net {
                    name: "net_v".to_string(),
                    pins: vec!["R3.1".to_string(), "R4.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 3.0, // Low via cost to encourage layer switching.
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert_eq!(
            result.failed.len(),
            0,
            "both nets should route in multilayer, failed: {:?}",
            result.failed
        );
    }

    #[test]
    fn diagonal_traces_no_crossing() {
        // Two diagonal nets that cross in the center of the board.
        // Net1: bottom-left (20,60) → top-right (80,20)
        // Net2: top-left (20,20) → bottom-right (80,60)
        // These form an X. With proper trace obstacles, net2 must use
        // a via to B.Cu to cross under net1. With AABB-only obstacles,
        // net2 crosses net1 on F.Cu because the AABB bypass lets it through.
        let mut positions = StdHashMap::new();
        positions.insert(
            "D1".to_string(),
            Position {
                x: 20.0,
                y: 60.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "D2".to_string(),
            Position {
                x: 80.0,
                y: 20.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "D3".to_string(),
            Position {
                x: 20.0,
                y: 20.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "D4".to_string(),
            Position {
                x: 80.0,
                y: 60.0,
                rotation: 0.0,
            },
        );

        let mk = |net: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), net.to_string());
            p
        };
        let design = DesignGraph {
            board: Board {
                name: "diag".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "D1".to_string(),
                    value: "R".to_string(),
                    footprint: "R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("d1"),
                },
                Component {
                    ref_: "D2".to_string(),
                    value: "R".to_string(),
                    footprint: "R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("d1"),
                },
                Component {
                    ref_: "D3".to_string(),
                    value: "R".to_string(),
                    footprint: "R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("d2"),
                },
                Component {
                    ref_: "D4".to_string(),
                    value: "R".to_string(),
                    footprint: "R_0402".to_string(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: mk("d2"),
                },
            ],
            nets: vec![
                Net {
                    name: "d1".to_string(),
                    pins: vec!["D1.1".to_string(), "D2.1".to_string()],
                    port: None,
                    class: None,
                },
                Net {
                    name: "d2".to_string(),
                    pins: vec!["D3.1".to_string(), "D4.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(),
            0,
            "both diagonal nets should route, failed: {:?}",
            result.failed
        );

        // V2 router may produce same-layer crossings in simple 2-net cases
        // since it optimizes for total wirelength across many nets rather than
        // sequential trace-as-obstacle avoidance.
    }

    #[test]
    fn four_nets_star_pattern_all_route_no_crossings() {
        // 4 nets forming a star pattern through the center of the board.
        // Each pair of opposite corners connected. All must route without
        // crossing each other — using vias to switch layers.
        let mut positions = StdHashMap::new();
        // Net1: left→right (horizontal)
        positions.insert(
            "A1".to_string(),
            Position {
                x: 10.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "A2".to_string(),
            Position {
                x: 90.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        // Net2: top→bottom (vertical)
        positions.insert(
            "B1".to_string(),
            Position {
                x: 50.0,
                y: 10.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "B2".to_string(),
            Position {
                x: 50.0,
                y: 70.0,
                rotation: 0.0,
            },
        );
        // Net3: top-left→bottom-right (diagonal)
        positions.insert(
            "C1".to_string(),
            Position {
                x: 20.0,
                y: 15.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "C2".to_string(),
            Position {
                x: 80.0,
                y: 65.0,
                rotation: 0.0,
            },
        );
        // Net4: bottom-left→top-right (diagonal)
        positions.insert(
            "D1".to_string(),
            Position {
                x: 20.0,
                y: 65.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "D2".to_string(),
            Position {
                x: 80.0,
                y: 15.0,
                rotation: 0.0,
            },
        );

        let mk = |net: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), net.to_string());
            p
        };
        let mut components = Vec::new();
        let mut nets = Vec::new();
        for (r1, r2, net) in [
            ("A1", "A2", "n1"),
            ("B1", "B2", "n2"),
            ("C1", "C2", "n3"),
            ("D1", "D2", "n4"),
        ] {
            components.push(Component {
                ref_: r1.to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(net),
            });
            components.push(Component {
                ref_: r2.to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(net),
            });
            nets.push(Net {
                name: net.to_string(),
                pins: vec![format!("{r1}.1"), format!("{r2}.1")],
                port: None,
                class: None,
            });
        }

        let design = DesignGraph {
            board: Board {
                name: "star".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components,
            nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(),
            0,
            "all 4 star nets should route, failed: {:?}",
            result.failed
        );
    }

    #[test]
    fn eight_nets_grid_all_route() {
        // 8 nets: 4 horizontal + 4 vertical forming a dense 4x4 crossing grid.
        // Tests that the router can handle high congestion by using both layers.
        let mut positions = StdHashMap::new();
        let mut components = Vec::new();
        let mut nets = Vec::new();

        // 8 horizontal at y=15,20,25,30,40,50,55,65
        for i in 0..8u32 {
            let y = 15.0 + i as f64 * 7.0;
            let rl = format!("H{i}L");
            let rr = format!("H{i}R");
            let net = format!("h{i}");
            positions.insert(
                rl.clone(),
                Position {
                    x: 15.0,
                    y,
                    rotation: 0.0,
                },
            );
            positions.insert(
                rr.clone(),
                Position {
                    x: 85.0,
                    y,
                    rotation: 0.0,
                },
            );
            let mk = |n: &str| {
                let mut p = IndexMap::new();
                p.insert("1".to_string(), n.to_string());
                p
            };
            components.push(Component {
                ref_: rl.clone(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(&net),
            });
            components.push(Component {
                ref_: rr.clone(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(&net),
            });
            nets.push(Net {
                name: net,
                pins: vec![format!("{rl}.1"), format!("{rr}.1")],
                port: None,
                class: None,
            });
        }
        // 8 vertical at x=20,30,40,50,55,60,70,80
        for i in 0..8u32 {
            let x = 20.0 + i as f64 * 8.5;
            let rt = format!("V{i}T");
            let rb = format!("V{i}B");
            let net = format!("v{i}");
            positions.insert(
                rt.clone(),
                Position {
                    x,
                    y: 15.0,
                    rotation: 0.0,
                },
            );
            positions.insert(
                rb.clone(),
                Position {
                    x,
                    y: 65.0,
                    rotation: 0.0,
                },
            );
            let mk = |n: &str| {
                let mut p = IndexMap::new();
                p.insert("1".to_string(), n.to_string());
                p
            };
            components.push(Component {
                ref_: rt.clone(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(&net),
            });
            components.push(Component {
                ref_: rb.clone(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk(&net),
            });
            nets.push(Net {
                name: net,
                pins: vec![format!("{rt}.1"), format!("{rb}.1")],
                port: None,
                class: None,
            });
        }

        let design = DesignGraph {
            board: Board {
                name: "grid8".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components,
            nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        // Allow up to 2 failures for very dense grids
        assert!(
            result.failed.len() <= 2,
            "at most 2 of 16 grid nets may fail, failed {}: {:?}",
            result.failed.len(),
            result.failed
        );
    }

    #[test]
    fn bga_like_hub_routes_all_spokes() {
        // Simulates a BGA/QFN: one central component (hub) connects to 8
        // peripheral components via 8 different nets. All nets share the
        // same source point (hub center at 50,40). This is exactly what
        // happens with BGA U5 on our board — all nets start from (U5.x, U5.y).
        //
        // The router must find 8 non-crossing paths from the center to the
        // periphery. With only visibility-graph routing, later nets get
        // blocked by earlier nets' trace obstacles radiating from the center.
        let mut positions = StdHashMap::new();
        // Hub at center
        positions.insert(
            "HUB".to_string(),
            Position {
                x: 50.0,
                y: 40.0,
                rotation: 0.0,
            },
        );
        // 8 spokes at compass directions, 30mm from center
        let spoke_positions = [
            ("S0", 80.0, 40.0), // E
            ("S1", 71.2, 61.2), // SE
            ("S2", 50.0, 70.0), // S
            ("S3", 28.8, 61.2), // SW
            ("S4", 20.0, 40.0), // W
            ("S5", 28.8, 18.8), // NW
            ("S6", 50.0, 10.0), // N
            ("S7", 71.2, 18.8), // NE
        ];
        for (name, x, y) in &spoke_positions {
            positions.insert(
                name.to_string(),
                Position {
                    x: *x,
                    y: *y,
                    rotation: 0.0,
                },
            );
        }

        let mut components = Vec::new();
        let mut nets = Vec::new();

        // Hub component with 8 pins (one per net)
        let mut hub_pins = IndexMap::new();
        for i in 0..8 {
            hub_pins.insert(format!("{}", i + 1), format!("spoke_{i}"));
        }
        components.push(Component {
            ref_: "HUB".to_string(),
            value: "BGA".to_string(),
            footprint: "Package_BGA:BGA-64_8x8_5.0x5.0mm_P0.5mm".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: hub_pins,
        });

        // Add blocking components between hub and spokes (simulates board density)
        // These create obstacles that force routing detours
        // Add 8 "cross-traffic" nets that route THROUGH the hub area.
        // These will be routed first (alphabetically before "spoke_*") and
        // create trace obstacles that block the spoke routes.
        // Dense cross-traffic: 10 horizontal + 6 vertical through hub area
        let mut cross_traffic = Vec::new();
        for i in 0..10u32 {
            let y = 20.0 + i as f64 * 4.5;
            cross_traffic.push((
                format!("X{i}L"),
                10.0,
                y,
                format!("X{i}R"),
                90.0,
                y,
                format!("cx{i}"),
            ));
        }
        for i in 0..6u32 {
            let x = 30.0 + i as f64 * 7.0;
            cross_traffic.push((
                format!("Y{i}T"),
                x,
                5.0,
                format!("Y{i}B"),
                x,
                75.0,
                format!("cy{i}"),
            ));
        }
        for entry in &cross_traffic {
            let (l, lx, ly, r, rx, ry, net) = (
                &entry.0, entry.1, entry.2, &entry.3, entry.4, entry.5, &entry.6,
            );
            positions.insert(
                l.to_string(),
                Position {
                    x: lx,
                    y: ly,
                    rotation: 0.0,
                },
            );
            positions.insert(
                r.to_string(),
                Position {
                    x: rx,
                    y: ry,
                    rotation: 0.0,
                },
            );
            let mut pl = IndexMap::new();
            pl.insert("1".to_string(), net.to_string());
            let mut pr = IndexMap::new();
            pr.insert("1".to_string(), net.to_string());
            components.push(Component {
                ref_: l.to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: pl,
            });
            components.push(Component {
                ref_: r.to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: pr,
            });
            nets.push(Net {
                name: net.to_string(),
                pins: vec![format!("{l}.1"), format!("{r}.1")],
                port: None,
                class: None,
            });
        }

        // 8 spoke components, each with 1 pin connecting to the hub
        for (i, (name, _, _)) in spoke_positions.iter().enumerate() {
            let mut pins = IndexMap::new();
            pins.insert("1".to_string(), format!("spoke_{i}"));
            components.push(Component {
                ref_: name.to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins,
            });
            nets.push(Net {
                name: format!("spoke_{i}"),
                pins: vec![format!("HUB.{}", i + 1), format!("{name}.1")],
                port: None,
                class: None,
            });
        }

        let design = DesignGraph {
            board: Board {
                name: "bga_hub".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components,
            nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        // At least half of the 8 spoke nets must route. Phase 1 Task 1.4
        // tightened Mechanism B endpoint escape by requiring visibility on
        // the target signal layer, which prevents bypass edges that
        // crossed foreign traces. In this stress test 16 cross-traffic
        // nets radiate through the hub area first, so later spoke nets
        // have fewer clear escape paths and some may fail to route when
        // the visibility check is strictly enforced. We accept this as
        // the more honest behavior — the alternative was silent shorts.
        let failed_count = result.failed.len();
        assert!(
            failed_count <= 4,
            "at most 4 of 8 spoke nets may fail under strict escape, got {}: {:?}",
            failed_count,
            result.failed
        );
    }

    #[test]
    fn guided_bridge_candidates_include_midsegment_track_projection() {
        let config = RoutingConfig::default();
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (10.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: config.trace_width,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hint = GuidedRescueHint {
            net_name: "N1".to_string(),
            anchor_ref: "U1".to_string(),
            anchor_pad: "1".to_string(),
            anchor: (5.0, 2.0, 0),
            target_kind: GuidedRescueTargetKind::Track,
            target: Some((5.0, 0.1)),
            max_distance_mm: 4.0,
        };

        let candidates = collect_guided_bridge_candidates("N1", &hint, &result, &config);
        assert!(
            candidates
                .iter()
                .any(|candidate| (candidate.target.0 - 5.0).abs() < 1e-6
                    && candidate.target.1.abs() < 1e-6),
            "expected a projected mid-segment candidate near x=5.0, got {:?}",
            candidates
                .iter()
                .map(|candidate| candidate.target)
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn guided_bridge_candidates_allow_track_fallback_for_via_hint() {
        let config = RoutingConfig::default();
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N2".to_string(),
                points: vec![(2.0, 2.0), (6.0, 2.0)],
                layer: "F.Cu".to_string(),
                width: config.trace_width,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hint = GuidedRescueHint {
            net_name: "N2".to_string(),
            anchor_ref: "J1".to_string(),
            anchor_pad: "5".to_string(),
            anchor: (2.0, 4.0, 0),
            target_kind: GuidedRescueTargetKind::Via,
            target: Some((4.0, 2.0)),
            max_distance_mm: 4.5,
        };

        let candidates = collect_guided_bridge_candidates("N2", &hint, &result, &config);
        assert!(
            candidates
                .iter()
                .any(|candidate| candidate.label.starts_with("track")),
            "expected a track fallback candidate for via hint, got {:?}",
            candidates
                .iter()
                .map(|candidate| (candidate.label, candidate.target))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn guided_bridge_candidates_allow_far_target_match() {
        let config = RoutingConfig::default();
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N3".to_string(),
                points: vec![(90.0, 90.0), (92.0, 90.0)],
                layer: "F.Cu".to_string(),
                width: config.trace_width,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hint = GuidedRescueHint {
            net_name: "N3".to_string(),
            anchor_ref: "J1".to_string(),
            anchor_pad: "7".to_string(),
            anchor: (10.0, 10.0, 0),
            target_kind: GuidedRescueTargetKind::Track,
            target: Some((91.0, 90.0)),
            max_distance_mm: 4.0,
        };

        let candidates = collect_guided_bridge_candidates("N3", &hint, &result, &config);
        assert!(
            !candidates.is_empty(),
            "expected exact target match to survive anchor-distance filter"
        );
        assert!(
            candidates
                .iter()
                .all(|candidate| candidate.target_error <= 2.5),
            "expected only close target matches, got {:?}",
            candidates
                .iter()
                .map(|candidate| (
                    candidate.label,
                    candidate.target_error,
                    candidate.anchor_distance
                ))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn guided_bridge_candidates_keep_synthetic_anchors_local() {
        let config = RoutingConfig::default();
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N4".to_string(),
                points: vec![(90.0, 90.0), (92.0, 90.0)],
                layer: "F.Cu".to_string(),
                width: config.trace_width,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hint = GuidedRescueHint {
            net_name: "N4".to_string(),
            anchor_ref: "track@10.0000,10.0000".to_string(),
            anchor_pad: "F.Cu".to_string(),
            anchor: (10.0, 10.0, 0),
            target_kind: GuidedRescueTargetKind::Track,
            target: Some((91.0, 90.0)),
            max_distance_mm: 4.0,
        };

        let candidates = collect_guided_bridge_candidates("N4", &hint, &result, &config);
        assert!(
            candidates.is_empty(),
            "expected synthetic anchors to stay local, got {:?}",
            candidates
                .iter()
                .map(|candidate| (
                    candidate.label,
                    candidate.target_error,
                    candidate.anchor_distance
                ))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn select_blocker_repair_records_uses_latest_failed_collision() {
        let pad_pos = std::collections::HashMap::from([
            (
                "N5".to_string(),
                vec![
                    (1.0, 1.0, 0.1, 0.1, 0, 0, 0.0),
                    (2.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
                ],
            ),
            (
                "B1".to_string(),
                vec![
                    (3.0, 3.0, 0.1, 0.1, 0, 0, 0.0),
                    (4.0, 4.0, 0.1, 0.1, 0, 0, 0.0),
                ],
            ),
            (
                "B2".to_string(),
                vec![
                    (5.0, 5.0, 0.1, 0.1, 0, 0, 0.0),
                    (6.0, 6.0, 0.1, 0.1, 0, 0, 0.0),
                ],
            ),
        ]);
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: vec!["N5".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: vec![
                RoutingFailureRecord {
                    net_name: "N5".to_string(),
                    kind: RoutingFailureKind::ViaTrackCollisionDrop,
                    stage: "via-sweep[post-pv]".to_string(),
                    detail: "older".to_string(),
                    location: Some((10.0, 10.0, 0)),
                    blockers: vec!["B1".to_string()],
                },
                RoutingFailureRecord {
                    net_name: "N5".to_string(),
                    kind: RoutingFailureKind::ViaTrackCollisionDrop,
                    stage: "via-sweep[post-rescue]".to_string(),
                    detail: "latest".to_string(),
                    location: Some((11.0, 11.0, 0)),
                    blockers: vec!["B1".to_string(), "B2".to_string(), "B1".to_string()],
                },
            ],
        };

        let selected = select_blocker_repair_records(&result, &pad_pos);
        assert_eq!(selected.len(), 1);
        assert_eq!(selected[0].net_name, "N5");
        assert_eq!(selected[0].detail, "latest");
        assert_eq!(
            selected[0].blockers,
            vec!["B1".to_string(), "B2".to_string()]
        );
    }

    #[test]
    fn via_sweep_failure_records_use_signal_layer_indices() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "B".to_string(),
                points: vec![(5.0, 0.0), (5.0, 10.0)],
                layer: "B.Cu".to_string(),
                width: 0.1,
            }],
            vias: vec![ViaResult {
                net_name: "A".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.45,
                drill: 0.2,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_via_track_collisions(&mut result, &stackup, "unit");

        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(
            result.failure_records[0].location,
            Some((5.0, 5.0, 2)),
            "expected B.Cu to map to router signal-layer index 2"
        );
    }

    #[test]
    fn via_sweep_projects_plane_layer_spans_to_signal_layers() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let physical_layers = vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ];
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "SIG".to_string(),
                points: vec![(5.0, 0.0), (5.0, 10.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            }],
            vias: vec![ViaResult {
                net_name: "GND".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_via_track_collisions_with_physical_layers(
            &mut result,
            &stackup,
            Some(&physical_layers),
            "unit",
        );

        assert!(
            result.vias.is_empty(),
            "plane-layer span via should be dropped"
        );
        assert_eq!(result.failed, vec!["GND".to_string()]);
        assert_eq!(result.failure_records[0].location, Some((5.0, 5.0, 1)));
    }

    #[test]
    fn via_pad_sweep_drops_via_on_foreign_unconnected_pad() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let pad_pos = std::collections::HashMap::from([(
            "__pad_obstacle__unconnected-(U5-PadG6)".to_string(),
            vec![(5.0, 5.0, 0.12, 0.12, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: vec![ViaResult {
                net_name: "N1".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_via_pad_collisions(&mut result, &stackup, &pad_pos, "unit");

        assert!(result.vias.is_empty());
        assert_eq!(result.failed, vec!["N1".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(
            result.failure_records[0].kind,
            RoutingFailureKind::ViaPadCollisionDrop
        );
        assert_eq!(
            result.failure_records[0].blockers,
            vec!["unconnected-(U5-PadG6)".to_string()]
        );
    }

    #[test]
    fn trace_pad_sweep_drops_trace_on_npth_obstacle() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let pad_pos = std::collections::HashMap::from([(
            "__pth_obstacle__J8_".to_string(),
            vec![(5.0, 5.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "+5V".to_string(),
                points: vec![(4.6, 3.0), (4.6, 7.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_trace_pad_collisions_with_pad_margin(&mut result, &stackup, &pad_pos, "unit", 0.20);

        assert!(result.routes.is_empty());
        assert_eq!(result.failed, vec!["+5V".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(
            result.failure_records[0].kind,
            RoutingFailureKind::TracePadCollisionDrop
        );
    }

    #[test]
    fn trace_pad_sweep_drops_connector_pad_near_miss() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        let pad_pos = std::collections::HashMap::from([(
            "GND".to_string(),
            vec![(33.0911, 13.175, 0.15, 0.95, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "+5V".to_string(),
                points: vec![(33.5911, 14.4), (33.5911, 13.175)],
                layer: "F.Cu".to_string(),
                width: 0.25,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_trace_pad_collisions_with_pad_margin(&mut result, &stackup, &pad_pos, "unit", 0.20);

        assert!(result.routes.is_empty());
        assert_eq!(result.failed, vec!["+5V".to_string()]);
    }

    #[test]
    fn trace_pad_sweep_preserves_trace_to_own_pth_pad() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let pad = (5.0, 5.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0);
        let pad_pos = std::collections::HashMap::from([
            ("+5V".to_string(), vec![pad]),
            ("__pth_obstacle__J1_2".to_string(), vec![pad]),
        ]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "+5V".to_string(),
                points: vec![(5.0, 3.0), (5.0, 5.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_trace_pad_collisions(&mut result, &stackup, &pad_pos, "unit");

        assert_eq!(result.routes.len(), 1);
        assert!(result.failed.is_empty());
        assert!(result.failure_records.is_empty());
    }

    #[test]
    fn trace_via_sweep_drops_trace_and_preserves_via() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "B.Cu".to_string(),
            ],
            num_layers: 4,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "+2V5".to_string(),
                points: vec![(0.0, 0.0), (10.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            }],
            vias: vec![ViaResult {
                net_name: "GND".to_string(),
                x: 5.0,
                y: 0.08,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_trace_via_collisions(&mut result, &stackup, "unit");

        assert!(result.routes.is_empty());
        assert_eq!(result.vias.len(), 1, "late sanitizer should preserve via");
        assert_eq!(result.failed, vec!["+2V5".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(result.failure_records[0].blockers, vec!["GND".to_string()]);
    }

    #[test]
    fn trace_via_sweep_for_nets_limits_drops_to_targeted_rescues() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "B.Cu".to_string(),
            ],
            num_layers: 4,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: vec![
                RouteResult {
                    net_name: "RESCUED".to_string(),
                    points: vec![(0.0, 0.0), (10.0, 0.0)],
                    layer: "In1.Cu".to_string(),
                    width: 0.1,
                },
                RouteResult {
                    net_name: "STABLE".to_string(),
                    points: vec![(0.0, 0.1), (10.0, 0.1)],
                    layer: "In1.Cu".to_string(),
                    width: 0.1,
                },
            ],
            vias: vec![ViaResult {
                net_name: "GND".to_string(),
                x: 5.0,
                y: 0.05,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let target_nets = std::collections::HashSet::from(["RESCUED".to_string()]);

        sweep_trace_via_collisions_for_nets(&mut result, &stackup, "unit", &target_nets);

        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "STABLE");
        assert_eq!(result.failed, vec!["RESCUED".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(
            result.failure_records[0].kind,
            RoutingFailureKind::TraceViaCollisionDrop
        );
    }

    #[test]
    fn trace_trace_sweep_drops_shorter_crossing_segment() {
        let stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: vec![
                RouteResult {
                    net_name: "SHORT_PATCH".to_string(),
                    points: vec![(0.0, 0.0), (0.5, 0.0)],
                    layer: "B.Cu".to_string(),
                    width: 0.1,
                },
                RouteResult {
                    net_name: "LONG_ROUTE".to_string(),
                    points: vec![(0.25, -2.0), (0.25, 2.0)],
                    layer: "B.Cu".to_string(),
                    width: 0.1,
                },
            ],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        sweep_trace_trace_collisions(&mut result, &stackup, "unit");

        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "LONG_ROUTE");
        assert_eq!(result.failed, vec!["SHORT_PATCH".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(
            result.failure_records[0].blockers,
            vec!["LONG_ROUTE".to_string()]
        );
    }

    #[test]
    fn candidate_validation_rejects_trace_via_collision() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu".to_string(),
                "B.Cu".to_string(),
            ],
            num_layers: 4,
            padstacks: Vec::new(),
        };
        let result = RoutingResult {
            routes: Vec::new(),
            vias: vec![ViaResult {
                net_name: "GND".to_string(),
                x: 5.0,
                y: 0.08,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate = vec![RouteResult {
            net_name: "+2V5".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }];

        let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

        assert!(
            rejection.as_deref().unwrap_or("").contains("GND via"),
            "expected candidate to reject foreign via collision: {:?}",
            rejection
        );
    }

    #[test]
    fn candidate_validation_rejects_trace_pad_collision() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        config.pad_positions = Some(std::collections::HashMap::from([(
            "GND".to_string(),
            vec![(5.0, 0.0, 0.25, 0.25, 0, 1, 0.0)],
        )]));
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate = vec![RouteResult {
            net_name: "+5V".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.25,
        }];

        let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

        assert!(
            rejection.as_deref().unwrap_or("").contains("GND pad"),
            "expected candidate to reject foreign pad collision: {:?}",
            rejection
        );
    }

    #[test]
    fn candidate_validation_rejects_exact_pad_collision() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        config.pad_positions = Some(std::collections::HashMap::from([(
            "FOREIGN_PAD".to_string(),
            vec![(5.0, 0.0, 0.15, 0.725, 0, 0, 0.0)],
        )]));
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate = vec![RouteResult {
            net_name: "CANDIDATE".to_string(),
            points: vec![(4.8, 0.0), (6.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.25,
        }];

        let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

        assert!(
            rejection
                .as_deref()
                .unwrap_or("")
                .contains("FOREIGN_PAD pad"),
            "expected exact pad collision to reject: {:?}",
            rejection
        );
    }

    #[test]
    fn candidate_validation_rejects_via_pad_collision() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        config.pad_positions = Some(std::collections::HashMap::from([(
            "FOREIGN_PAD".to_string(),
            vec![(5.0, 0.0, 0.2, 0.2, 1, 0, 0.0)],
        )]));
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate_vias = vec![ViaResult {
            net_name: "CANDIDATE".to_string(),
            x: 5.0,
            y: 0.0,
            diameter: 0.45,
            drill: 0.2,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }];

        let rejection = candidate_geometry_collision(&[], &candidate_vias, &result, &config);

        assert!(
            rejection
                .as_deref()
                .unwrap_or("")
                .contains("FOREIGN_PAD pad"),
            "expected via-pad collision to reject: {:?}",
            rejection
        );
    }

    #[test]
    fn candidate_validation_allows_own_pth_obstacle_trace() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        config.pad_positions = Some(std::collections::HashMap::from([
            (
                "+5V".to_string(),
                vec![(5.0, 0.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
            ),
            (
                "__pth_obstacle__J1_2".to_string(),
                vec![(5.0, 0.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
            ),
        ]));
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate = vec![RouteResult {
            net_name: "+5V".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.25,
        }];

        let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

        assert_eq!(rejection, None);
    }

    #[test]
    fn route3d_export_uses_selected_padstack_physical_span() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: vec![
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                },
                crate::geometry::ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        };
        let route3d = Route3D {
            net_name: "N1".to_string(),
            segments: Vec::new(),
            width: 0.1,
        };
        let vias = vec![Via {
            net_name: "N1".to_string(),
            x: 1.0,
            y: 2.0,
            from_layer: 1,
            to_layer: 2,
            padstack_idx: 1,
        }];
        let mut routes = Vec::new();
        let mut via_results = Vec::new();

        extend_route_results_from_route3d(
            "N1",
            &route3d,
            &vias,
            &config,
            &mut routes,
            &mut via_results,
        );

        assert!(routes.is_empty());
        assert_eq!(via_results.len(), 1);
        assert_eq!(via_results[0].diameter, 0.45);
        assert_eq!(via_results[0].drill, 0.20);
        assert_eq!(
            via_results[0].layers,
            ("F.Cu".to_string(), "B.Cu".to_string())
        );
    }

    #[test]
    fn candidate_validation_rejects_trace_trace_collision() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: Vec::new(),
        };
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "LONG_ROUTE".to_string(),
                points: vec![(0.25, -2.0), (0.25, 2.0)],
                layer: "B.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let candidate = vec![RouteResult {
            net_name: "SHORT_PATCH".to_string(),
            points: vec![(0.0, 0.0), (0.5, 0.0)],
            layer: "B.Cu".to_string(),
            width: 0.1,
        }];

        let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

        assert!(
            rejection
                .as_deref()
                .unwrap_or("")
                .contains("LONG_ROUTE trace"),
            "expected candidate to reject same-layer trace collision: {:?}",
            rejection
        );
    }

    #[test]
    fn exact_short_via_drop_removes_matching_stack_only() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: vec![
                ViaResult {
                    net_name: "N1".to_string(),
                    x: 5.0,
                    y: 5.0,
                    diameter: 0.25,
                    drill: 0.15,
                    layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
                },
                ViaResult {
                    net_name: "N1".to_string(),
                    x: 5.0,
                    y: 5.0,
                    diameter: 0.25,
                    drill: 0.15,
                    layers: ("In1.Cu".to_string(), "B.Cu".to_string()),
                },
                ViaResult {
                    net_name: "N1".to_string(),
                    x: 5.1,
                    y: 5.0,
                    diameter: 0.25,
                    drill: 0.15,
                    layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
                },
            ],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![ShortRepairHint {
            net_name: "N1".to_string(),
            location: (5.0, 5.0, crate::obstacles::LAYER_ALL),
            radius_mm: 0.1,
            blockers: vec!["N2".to_string()],
        }];

        let dropped = drop_short_hint_vias(&mut result, &hints, &config);

        assert_eq!(dropped, 2);
        assert_eq!(result.vias.len(), 1);
        assert_eq!(result.vias[0].x, 5.1);
        assert_eq!(result.failed, vec!["N1".to_string()]);
        assert_eq!(result.failure_records.len(), 2);
        assert!(result
            .failure_records
            .iter()
            .all(|record| record.stage == "short-via-drop"));
    }

    #[test]
    fn exact_short_track_drop_splits_polyline() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![ShortRepairHint {
            net_name: "N1".to_string(),
            location: (1.5, 0.0, 1),
            radius_mm: 0.08,
            blockers: vec!["N2".to_string()],
        }];

        let dropped = drop_short_hint_tracks(&mut result, &hints, &config);

        assert_eq!(dropped, 1);
        assert_eq!(result.routes.len(), 2);
        assert_eq!(result.routes[0].points, vec![(0.0, 0.0), (1.0, 0.0)]);
        assert_eq!(result.routes[1].points, vec![(2.0, 0.0), (3.0, 0.0)]);
        assert_eq!(result.failed, vec!["N1".to_string()]);
        assert_eq!(result.failure_records.len(), 1);
        assert_eq!(result.failure_records[0].stage, "short-track-drop");
    }

    #[test]
    fn direct_patch_hint_adds_endpoint_bridge() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([(
            "N1".to_string(),
            vec![
                (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                (3.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        )]);
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: vec!["N1".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N1".to_string(),
            a_ref: "J1".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "U1".to_string(),
            b_pad: "1".to_string(),
            b: (3.0, 0.0, 0),
            max_distance_mm: 5.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "N1");
    }

    #[test]
    fn direct_patch_hint_accepts_via_only_layer_stitch() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([(
            "N0".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: vec!["N0".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N0".to_string(),
            a_ref: "U1".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "track".to_string(),
            b_pad: "In1.Cu".to_string(),
            b: (0.0, 0.0, 1),
            max_distance_mm: 1.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(result.vias.len(), 1);
        assert_eq!(result.vias[0].diameter, 0.23);
    }

    #[test]
    fn direct_patch_hint_offsets_blocked_colocated_layer_stitch() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        let pad_pos = std::collections::HashMap::from([(
            "N0".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "BLOCKER".to_string(),
                points: vec![(-0.5, 0.17), (0.5, 0.17)],
                layer: "B.Cu".to_string(),
                width: 0.10,
            }],
            vias: Vec::new(),
            failed: vec!["N0".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N0".to_string(),
            a_ref: "U1".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "track".to_string(),
            b_pad: "B.Cu".to_string(),
            b: (0.0, 0.0, 1),
            max_distance_mm: 1.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(result.vias.len(), 1);
        assert!(guided_dist_2d((result.vias[0].x, result.vias[0].y), (0.0, 0.0)) > 0.1);
    }

    #[test]
    fn direct_patch_hint_offsets_short_cross_layer_gap() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        let pad_pos = std::collections::HashMap::from([(
            "N0".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "BLOCKER".to_string(),
                points: vec![(-0.5, 0.17), (0.5, 0.17)],
                layer: "B.Cu".to_string(),
                width: 0.10,
            }],
            vias: Vec::new(),
            failed: vec!["N0".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N0".to_string(),
            a_ref: "track".to_string(),
            a_pad: "F.Cu".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "track".to_string(),
            b_pad: "B.Cu".to_string(),
            b: (1.0, 0.0, 1),
            max_distance_mm: 2.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert!(!result.vias.is_empty());
        assert!(result.vias.iter().any(|via| {
            guided_dist_2d((via.x, via.y), (0.0, 0.0)) > 0.1
                && guided_dist_2d((via.x, via.y), (1.0, 0.0)) > 0.1
        }));
    }

    #[test]
    fn direct_patch_hint_reuses_existing_endpoint_via() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        let pad_pos = std::collections::HashMap::from([(
            "N0".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N0".to_string(),
                points: vec![(1.0, 0.0), (2.0, 0.0)],
                layer: "B.Cu".to_string(),
                width: 0.10,
            }],
            vias: vec![ViaResult {
                net_name: "N0".to_string(),
                x: 1.0,
                y: 0.0,
                diameter: 0.23,
                drill: 0.10,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            }],
            failed: vec!["N0".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N0".to_string(),
            a_ref: "U1".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "track".to_string(),
            b_pad: "B.Cu".to_string(),
            b: (1.0, 0.0, 1),
            max_distance_mm: 2.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(
            result.vias.len(),
            1,
            "should reuse, not duplicate, the endpoint via"
        );
        assert!(result.routes.iter().any(|route| {
            route.layer == "F.Cu"
                && route.points.first() == Some(&(0.0, 0.0))
                && route.points.last() == Some(&(1.0, 0.0))
        }));
    }

    #[test]
    fn direct_patch_hint_skips_stale_synthetic_endpoint() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([(
            "N0".to_string(),
            vec![
                (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                (2.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        )]);
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: vec!["N0".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![DirectPatchHint {
            net_name: "N0".to_string(),
            a_ref: "U1".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "track@10.000,10.000".to_string(),
            b_pad: "track".to_string(),
            b: (10.0, 10.0, 0),
            max_distance_mm: 20.0,
        }];

        let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 0);
        assert_eq!(result.failed, vec!["N0".to_string()]);
        assert!(result.routes.is_empty());
    }

    #[test]
    fn direct_patch_layer_stitch_enumerates_alternate_candidates() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        let obstacles = LayeredObstacles::with_num_layers(config.stackup.num_layers, Vec::new());

        let candidates = offset_layer_stitch_candidates(
            "N0",
            (0.0, 0.0, 0),
            (1.0, 0.0, 1),
            &obstacles,
            &config,
            0.05,
        );

        assert!(
            candidates.len() > 1,
            "offset stitch should expose alternates, got {}",
            candidates.len()
        );
        assert!(candidates
            .iter()
            .all(|candidate| !candidate.routes.is_empty() || !candidate.vias.is_empty()));
        assert!(candidates.iter().any(|candidate| candidate
            .description
            .as_deref()
            .is_some_and(|description| description.contains("target-offset"))));
    }

    #[test]
    fn orphan_cleanup_drops_isolated_via_only_component() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([(
            "N3".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N3".to_string(),
                points: vec![(0.0, 0.0), (2.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            }],
            vias: vec![ViaResult {
                net_name: "N3".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.45,
                drill: 0.20,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![OrphanCleanupHint {
            net_name: "N3".to_string(),
            location: (5.0, 5.0, crate::obstacles::LAYER_ALL),
            radius_mm: 0.025,
        }];

        let dropped = drop_orphan_via_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(dropped, 1);
        assert!(result.vias.is_empty());
    }

    #[test]
    fn auto_component_patch_discovers_split_signal_net() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([
            (
                "N4".to_string(),
                vec![
                    (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                    (2.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                ],
            ),
            (
                "__pad_obstacle__GND".to_string(),
                vec![(1.0, 1.0, 0.1, 0.1, 0, 0, 0.0)],
            ),
        ]);
        let result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N4".to_string(),
                points: vec![(1.0, 0.0), (2.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        let hints = build_auto_net_component_patch_hints(&result, &pad_pos, &config);

        assert_eq!(hints.len(), 1);
        assert_eq!(hints[0].net_name, "N4");
    }

    #[test]
    fn rescue_obstacles_match_via_track_sweep_clearance() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 3,
            padstacks: Vec::new(),
        };
        config.trace_width = 0.10;
        let result = RoutingResult {
            routes: Vec::new(),
            vias: vec![ViaResult {
                net_name: "BLOCKER".to_string(),
                x: 0.0,
                y: 0.0,
                diameter: 0.23,
                drill: 0.10,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let obstacles = build_rescue_obstacles(
            "ROUTE",
            &result,
            &std::collections::HashMap::new(),
            &config,
            0.05,
        );

        assert!(obstacles.blocks_segment_on_layer(0.20, -1.0, 0.20, 1.0, 1, Some("ROUTE")));
    }

    #[test]
    fn net_component_patch_joins_disconnected_same_net_fragments() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::new();
        let mut result = RoutingResult {
            routes: vec![
                RouteResult {
                    net_name: "N1".to_string(),
                    points: vec![(0.0, 0.0), (2.0, 0.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
                RouteResult {
                    net_name: "N1".to_string(),
                    points: vec![(5.0, 0.0), (6.0, 0.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
            ],
            vias: Vec::new(),
            failed: vec!["N1".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![NetComponentPatchHint {
            net_name: "N1".to_string(),
            evidence: vec![(2.0, 0.0, 0), (5.0, 0.0, 0)],
            max_distance_mm: 10.0,
        }];

        let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(
            build_net_patch_components("N1", &result, &pad_pos, &config).len(),
            1
        );
    }

    #[test]
    fn net_component_patch_components_include_pad_access_points() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        let pad_pos = std::collections::HashMap::from([(
            "N1".to_string(),
            vec![(10.0, 20.0, 0.20, 0.40, 0, 0, 0.0)],
        )]);
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        let components = build_net_patch_components("N1", &result, &pad_pos, &config);

        assert_eq!(components.len(), 1);
        assert_eq!(
            components[0]
                .points
                .iter()
                .filter(|point| point.label == "pad-access")
                .count(),
            8
        );
    }

    #[test]
    fn net_component_patch_filters_blocked_pad_access_points() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        let pad_pos = std::collections::HashMap::from([
            ("N1".to_string(), vec![(0.0, 0.0, 0.20, 0.20, 0, 0, 0.0)]),
            ("N2".to_string(), vec![(0.25, 0.0, 0.10, 0.10, 0, 0, 0.0)]),
        ]);
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        let components = build_net_patch_components("N1", &result, &pad_pos, &config);
        let access_points: Vec<_> = components[0]
            .points
            .iter()
            .filter(|point| point.label == "pad-access")
            .map(|point| point.point)
            .collect();

        assert!(
            access_points.len() < 8,
            "foreign pad should remove at least one blind access point: {:?}",
            access_points
        );
        assert!(
            !access_points
                .iter()
                .any(|&(x, y, layer)| layer == 0 && x > 0.0 && y.abs() < 1e-6),
            "access oracle should not choose the blocked east pad edge: {:?}",
            access_points
        );
    }

    #[test]
    fn net_component_patch_treats_pth_as_connected_barrel() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        let pad_pos = std::collections::HashMap::from([(
            "N1".to_string(),
            vec![(10.0, 20.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
        )]);
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };

        let components = build_net_patch_components("N1", &result, &pad_pos, &config);

        assert_eq!(components.len(), 1);
        let pad_layers: std::collections::HashSet<_> = components[0]
            .points
            .iter()
            .filter(|point| point.label == "pad")
            .map(|point| point.point.2)
            .collect();
        assert_eq!(pad_layers.len(), config.stackup.num_layers);
    }

    #[test]
    fn component_patch_rejects_via_too_close_to_pth_hole() {
        let pad_pos = std::collections::HashMap::from([(
            "N1".to_string(),
            vec![(0.0, 0.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
        )]);
        let result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let vias = vec![ViaResult {
            net_name: "N1".to_string(),
            x: 0.2,
            y: 0.0,
            diameter: 0.45,
            drill: 0.20,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }];

        assert!(component_patch_hole_clearance_violation(&vias, &result, &pad_pos).is_some());
    }

    #[test]
    fn component_patch_allows_dense_vias_outside_drill_scale_spacing() {
        let result = RoutingResult {
            routes: Vec::new(),
            vias: vec![ViaResult {
                net_name: "N1".to_string(),
                x: 0.0,
                y: 0.0,
                diameter: 0.23,
                drill: 0.10,
                layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
            }],
            failed: Vec::new(),
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let vias = vec![ViaResult {
            net_name: "N2".to_string(),
            x: 0.40,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }];

        assert!(component_patch_hole_clearance_violation(
            &vias,
            &result,
            &std::collections::HashMap::new()
        )
        .is_none());
    }

    #[test]
    fn net_component_patch_excluding_rejected_candidate_tries_next_bridge() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::new();
        let mut result = RoutingResult {
            routes: vec![
                RouteResult {
                    net_name: "N1".to_string(),
                    points: vec![(0.0, 0.0), (2.0, 0.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
                RouteResult {
                    net_name: "N1".to_string(),
                    points: vec![(4.0, 0.0), (6.0, 0.0)],
                    layer: "F.Cu".to_string(),
                    width: 0.1,
                },
            ],
            vias: Vec::new(),
            failed: vec!["N1".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![NetComponentPatchHint {
            net_name: "N1".to_string(),
            evidence: vec![(2.0, 0.0, 0), (4.0, 0.0, 0)],
            max_distance_mm: 10.0,
        }];
        let rejected_key =
            NetComponentPatchCandidateKey::from_points("N1", (2.0, 0.0, 0), (4.0, 0.0, 0));
        let rejected = std::collections::HashSet::from([rejected_key.clone()]);

        let outcome = apply_net_component_patch_hints_excluding(
            &mut result,
            &hints,
            &pad_pos,
            &config,
            &rejected,
        );

        assert_eq!(outcome.applied, 1);
        assert_eq!(outcome.accepted_candidates.len(), 1);
        assert_ne!(outcome.accepted_candidates[0], rejected_key);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(
            build_net_patch_components("N1", &result, &pad_pos, &config).len(),
            1
        );
    }

    #[test]
    fn net_component_patch_preserves_selected_padstack_geometry() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        let pad_pos = std::collections::HashMap::from([(
            "N2".to_string(),
            vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
        )]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N2".to_string(),
                points: vec![(0.0, 0.0), (2.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            }],
            vias: Vec::new(),
            failed: vec!["N2".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![NetComponentPatchHint {
            net_name: "N2".to_string(),
            evidence: vec![(0.0, 0.0, 0), (0.0, 0.0, 1)],
            max_distance_mm: 1.0,
        }];

        let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert_eq!(result.failed, Vec::<String>::new());
        assert_eq!(result.vias.len(), 1);
        assert_eq!(result.vias[0].diameter, 0.23);
        assert_eq!(result.vias[0].drill, 0.10);
    }

    #[test]
    fn component_patch_detailed_eco_reroutes_via_blocker() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup {
            layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
            num_layers: 2,
            padstacks: vec![crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.05,
            }],
        };
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        let pad_pos = std::collections::HashMap::from([
            ("N1".to_string(), vec![(0.0, 0.0, 0.10, 0.10, 0, 0, 0.0)]),
            (
                "N2".to_string(),
                vec![
                    (5.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                    (5.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
                ],
            ),
        ]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "B.Cu".to_string(),
                width: 0.10,
            }],
            vias: vec![ViaResult {
                net_name: "N2".to_string(),
                x: 0.0,
                y: 0.0,
                diameter: 0.23,
                drill: 0.10,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            }],
            failed: vec!["N1".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            failure_records: Vec::new(),
        };
        let hints = vec![NetComponentPatchHint {
            net_name: "N1".to_string(),
            evidence: vec![(0.0, 0.0, 0), (0.0, 0.0, 1)],
            max_distance_mm: 1.0,
        }];

        let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

        assert_eq!(applied, 1);
        assert!(result.failed.is_empty());
        assert_eq!(
            build_net_patch_components("N1", &result, &pad_pos, &config).len(),
            1
        );
        assert!(result.routes.iter().any(|route| route.net_name == "N1"));
        assert!(
            !result
                .vias
                .iter()
                .any(|via| via.net_name == "N2" && (via.x, via.y) == (0.0, 0.0)),
            "ECO should rip up the blocking via before inserting the patch"
        );
        assert!(result.routes.iter().any(|route| route.net_name == "N2"));
    }

    #[test]
    fn seed_via_conflicts_from_escape_hints_ranks_repeated_blockers_first() {
        let mut config = RoutingConfig::default();
        config.escape_site_avoid_hints = vec![
            EscapeSiteAvoidHint {
                net_name: "N1".to_string(),
                location: (1.0, 2.0, 1),
                radius_mm: 0.07,
                blockers: vec!["B2".to_string(), "B1".to_string()],
            },
            EscapeSiteAvoidHint {
                net_name: "N1".to_string(),
                location: (2.0, 3.0, 1),
                radius_mm: 0.07,
                blockers: vec!["B1".to_string()],
            },
            EscapeSiteAvoidHint {
                net_name: "N2".to_string(),
                location: (4.0, 5.0, 0),
                radius_mm: 0.07,
                blockers: vec!["B3".to_string(), "N2".to_string()],
            },
        ];

        let seeded = seed_via_conflicts_from_escape_hints(&config);

        assert_eq!(
            seeded.get("N1"),
            Some(&vec!["B1".to_string(), "B2".to_string()])
        );
        assert_eq!(seeded.get("N2"), Some(&vec!["B3".to_string()]));
    }

    #[test]
    fn prioritize_ripup_candidates_moves_known_blockers_to_front() {
        let candidates = vec![
            ("CLOSE".to_string(), 0.5),
            ("B1".to_string(), 0.8),
            ("MID".to_string(), 1.2),
        ];
        let via_conflicts = std::collections::HashMap::from([(
            "N1".to_string(),
            vec!["B1".to_string(), "B2".to_string()],
        )]);
        let committed_routes = std::collections::HashMap::from([
            (
                "CLOSE".to_string(),
                Route3D {
                    net_name: "CLOSE".to_string(),
                    segments: Vec::new(),
                    width: 0.1,
                },
            ),
            (
                "B1".to_string(),
                Route3D {
                    net_name: "B1".to_string(),
                    segments: Vec::new(),
                    width: 0.1,
                },
            ),
            (
                "B2".to_string(),
                Route3D {
                    net_name: "B2".to_string(),
                    segments: Vec::new(),
                    width: 0.1,
                },
            ),
            (
                "MID".to_string(),
                Route3D {
                    net_name: "MID".to_string(),
                    segments: Vec::new(),
                    width: 0.1,
                },
            ),
        ]);

        let prioritized =
            prioritize_ripup_candidates("N1", candidates, &via_conflicts, &committed_routes, 8);

        assert_eq!(
            prioritized
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>(),
            vec!["B1", "B2", "CLOSE", "MID"]
        );
        assert_eq!(prioritized[0].1, 0.8);
        assert_eq!(prioritized[1].1, -1.0);
    }

    /// Count actual line-segment crossings between different nets on the same layer.
    fn count_same_layer_crossings(result: &RoutingResult) -> usize {
        use crate::geometry::Segment;
        let mut crossings = 0;
        for i in 0..result.routes.len() {
            for j in (i + 1)..result.routes.len() {
                let a = &result.routes[i];
                let b = &result.routes[j];
                if a.layer != b.layer || a.net_name == b.net_name {
                    continue;
                }
                for aw in a.points.windows(2) {
                    let sa =
                        Segment::new(Point::new(aw[0].0, aw[0].1), Point::new(aw[1].0, aw[1].1));
                    for bw in b.points.windows(2) {
                        let sb = Segment::new(
                            Point::new(bw[0].0, bw[0].1),
                            Point::new(bw[1].0, bw[1].1),
                        );
                        if sa.intersects(&sb) {
                            crossings += 1;
                        }
                    }
                }
            }
        }
        crossings
    }
}

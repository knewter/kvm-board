/// True iff `name` looks like a power-rail net. Used to widen trace width for
/// power nets that do not have a copper plane in the stackup.
pub fn is_power_net(name: &str) -> bool {
    let local = name.rsplit('/').next().unwrap_or(name).trim();
    let normalized = local
        .trim_matches(|c: char| c == '"' || c == '\'' || c == '`')
        .to_ascii_uppercase();
    let n = normalized.as_str();

    let mut chars = n.chars();
    if matches!(chars.next(), Some('+') | Some('-'))
        && chars.next().is_some_and(|c| c.is_ascii_digit())
    {
        return true;
    }

    const EXACT_RAIL_NAMES: &[&str] = &[
        "VCC", "VDD", "VEE", "VSS", "VBAT", "VBUS", "VIN", "VOUT", "VSYS", "VUSB", "VAUX", "VREF",
    ];
    if EXACT_RAIL_NAMES.contains(&n) {
        return true;
    }

    const RAIL_PREFIXES: &[&str] = &[
        "VCC", "VDD", "VEE", "VSS", "VBAT", "VBUS", "VIN", "VOUT", "VSYS", "VUSB", "VAUX", "VREF",
    ];
    RAIL_PREFIXES.iter().any(|prefix| {
        n.strip_prefix(prefix).is_some_and(|suffix| {
            !suffix.is_empty()
                && suffix
                    .chars()
                    .next()
                    .is_some_and(|c| c.is_ascii_digit() || matches!(c, '_' | '-' | '+' | '.'))
        })
    })
}

pub fn is_ground_net(name: &str) -> bool {
    let local = name.rsplit('/').next().unwrap_or(name).trim();
    let normalized = local
        .trim_matches(|c: char| c == '"' || c == '\'' || c == '`')
        .to_ascii_uppercase();
    matches!(
        normalized.as_str(),
        "GND" | "AGND" | "DGND" | "PGND" | "GNDA" | "GNDD" | "GNDREF"
    ) || normalized.ends_with("_GND")
        || normalized.ends_with("-GND")
}

pub(crate) fn net_patch_quantized_point(point: (f64, f64, u8)) -> (i64, i64, u8) {
    const QUANT: f64 = 10_000.0;
    (
        (point.0 * QUANT).round() as i64,
        (point.1 * QUANT).round() as i64,
        point.2,
    )
}

/// Per-round rescue budget. When exceeded, the offending net is added to the
/// `failed` set and rescue continues on the next net. `0` disables the cap
/// (legacy behavior).
#[derive(Debug, Clone, Copy)]
pub struct RescueBudget {
    pub max_per_net: usize,
    pub max_total: usize,
}

impl Default for RescueBudget {
    fn default() -> Self {
        Self {
            max_per_net: 8,
            max_total: 200,
        }
    }
}

/// Configuration for the sequential router.
#[derive(Debug, Clone)]
pub struct RoutingConfig {
    /// Board width in mm. Used by router-side physical keepouts such as
    /// board-edge copper clearance.
    pub board_width: f64,
    /// Board height in mm. Used by router-side physical keepouts such as
    /// board-edge copper clearance.
    pub board_height: f64,
    /// Minimum copper-to-board-edge clearance in mm. KiCad's default board
    /// setup rule is 0.5mm; route centerlines and vias must stay far enough
    /// inside this wall for their actual copper geometry to clear the edge.
    pub board_edge_clearance: f64,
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
    /// Deprecated opt-in set for TMDS-style polarity-invert pad swapping.
    /// The retry is disabled by default because it perturbed dense BGA
    /// escapes and made the direct DRC repair path worse. It can still be
    /// enabled for experiments with `KVM_PAD_SWAP_RETRY=1`, but must be
    /// rebuilt around exact DRC gating and current escape reservations
    /// before it should be used in canonical runs.
    pub pad_swap_allowed_pairs: std::collections::HashSet<String>,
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
    /// Current-round BGA escape terminals emitted by fanout. These keep the
    /// pad→escape chain available to late ECO/component repair even if failed
    /// net rollback removed the temporary fanout copper.
    pub bga_escape_terminals: Vec<BgaEscapeTerminal>,
    /// Current-round BGA escape landing-site reservations. Main routing gets
    /// these through its initial obstacle set; late rescue/ECO rebuild their
    /// obstacle sets from `RoutingConfig`, so they need the same reservations
    /// here to preserve escape-column ownership after ripup and patching.
    pub bga_escape_site_reservations: Vec<crate::obstacles::Obstacle>,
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
    /// Per-round rescue budget. Caps the number of via-collision retry attempts
    /// per net (`max_per_net`) and in total across all nets (`max_total`).
    /// When a net hits `max_per_net`, it is force-added to `failed` and the
    /// retry loop moves on. `0` in either field disables that cap (legacy
    /// behavior). Defaults to `RescueBudget { max_per_net: 8, max_total: 200 }`.
    pub rescue_budget: RescueBudget,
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
pub struct BgaEscapeTerminal {
    pub net_name: String,
    pub pad_position: (f64, f64),
    pub escape_position: (f64, f64),
    pub fanout_layer: u8,
    pub inner_layer: u8,
    pub via_padstack_idx: u32,
    pub mid_point: Option<(f64, f64)>,
    pub stacked_to_layer: Option<u8>,
    pub stacked_via_padstack_idx: Option<u32>,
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
            board_width: 0.0,
            board_height: 0.0,
            board_edge_clearance: 0.5,
            clearance: 0.1,   // JLCPCB 6-layer minimum (0.09mm), 0.1mm for safety
            trace_width: 0.1, // JLCPCB 6-layer safe minimum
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
            pad_swap_allowed_pairs: std::collections::HashSet::new(),
            bga_escape_clearance: Some(0.09),
            initial_l_shape_demand: None,
            initial_layer_history: Vec::new(),
            guided_rescue_hints: Vec::new(),
            escape_site_avoid_hints: Vec::new(),
            bga_escape_terminals: Vec::new(),
            bga_escape_site_reservations: Vec::new(),
            short_repair_hints: Vec::new(),
            direct_patch_hints: Vec::new(),
            net_component_patch_hints: Vec::new(),
            constraints: designgraph::RoutingConstraints::default(),
            rescue_budget: RescueBudget::default(),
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

#[cfg(test)]
mod tests {
    use super::{is_ground_net, is_power_net};

    #[test]
    fn power_net_detection_accepts_generic_supply_rails() {
        for name in [
            "+12V",
            "+3V3",
            "-5V",
            "VBAT",
            "VBAT_SW",
            "VBUS",
            "VIN",
            "VOUT_5V",
            "VSYS",
            "/sheet/VCC3V3",
        ] {
            assert!(is_power_net(name), "{name}");
        }
    }

    #[test]
    fn power_net_detection_rejects_non_rail_signals() {
        for name in ["GPIO12", "SENSOR_VBAT_OK", "VIDEO0", "DCDC_EN", "AVOID"] {
            assert!(!is_power_net(name), "{name}");
        }
    }

    #[test]
    fn ground_net_detection_accepts_common_ground_names() {
        for name in ["GND", "AGND", "DGND", "PGND", "/sheet/GND", "USB_GND"] {
            assert!(is_ground_net(name), "{name}");
        }
    }

    #[test]
    fn ground_net_detection_rejects_non_ground_signals() {
        for name in ["GND_OK", "GPIO_GND_SENSE", "GROUND_FAULT", "+3V3"] {
            assert!(!is_ground_net(name), "{name}");
        }
    }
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

    pub(crate) fn push_fragment(
        &mut self,
        net_name: &str,
        kind: GuidedRescueTargetKind,
        point: (f64, f64, u8),
        label: &'static str,
    ) {
        let entry = self.by_net.entry(net_name.to_string()).or_default();
        entry.points.push(NetFragment { kind, point, label });
    }

    pub(crate) fn push_segment(&mut self, net_name: &str, a: (f64, f64), b: (f64, f64), layer: u8) {
        let entry = self.by_net.entry(net_name.to_string()).or_default();
        entry.segments.push(NetFragmentSegment { a, b, layer });
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RoutingEventKind {
    // Failure kinds (these contribute to failed_nets and the BlockerOracle).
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
    // Recovery kinds (do NOT contribute to BlockerOracle facts; informational
    // for per-net timelines).
    RecoveredByRipup,
    RecoveredByRescue,
    RecoveredByRecursiveShove,
    RecoveredByFinalShove,
}

impl RoutingEventKind {
    /// True if this kind represents a failure event (counted in
    /// failed_nets, contributes to BlockerOracle facts).
    pub fn is_failure(self) -> bool {
        !matches!(
            self,
            RoutingEventKind::RecoveredByRipup
                | RoutingEventKind::RecoveredByRescue
                | RoutingEventKind::RecoveredByRecursiveShove
                | RoutingEventKind::RecoveredByFinalShove
        )
    }
}

#[derive(Debug, Clone)]
pub struct RoutingEventRecord {
    pub net_name: String,
    pub kind: RoutingEventKind,
    pub stage: String,
    pub detail: String,
    pub location: Option<(f64, f64, u8)>,
    pub blockers: Vec<String>,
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
    /// Structured router events (failures and recoveries) emitted during
    /// route/recovery/validation.
    pub event_records: Vec<RoutingEventRecord>,
    /// Live and exported blocker/conflict facts learned during routing.
    pub blocker_oracle: crate::blocker_oracle::BlockerOracle,
    /// Diff-pair groups whose P↔N pad assignments were swapped at
    /// routing time to recover from N-side escape failure (TMDS
    /// polarity-invert workaround). Each entry is `(p_net, n_net)` and
    /// indicates that the routes/vias emitted for `p_net` actually land
    /// on the pads originally labelled `n_net` and vice versa. The
    /// finalizer must rewrite pad-net assignments on the affected
    /// footprints to match this, otherwise the PCB-level connectivity
    /// check will fail.
    pub swapped_pairs: Vec<(String, String)>,
    /// Names of nets that hit `RescueBudget::max_per_net` during this round
    /// and were force-added to `failed`. Empty when the budget is disabled
    /// or no net needed more rescue retries than allowed.
    pub rescue_budget_hits: Vec<String>,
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

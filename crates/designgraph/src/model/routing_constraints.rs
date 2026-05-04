//! Typed routing constraints, the unified source of truth that the router
//! consults instead of (a) reading scattered env vars and (b) using
//! hardcoded magic numbers.
//!
//! Today the router has ~47 env vars and ~20 hardcoded thresholds spread
//! across `crates/router/src/router.rs`. The SOTA gap "Constraint System"
//! calls for one typed constraint graph that every stage consults with the
//! same semantics. This module is the first batch — covering the constraints
//! the active session has touched (pin-access oracle, diff-pair
//! coupling/twin, topology-based prioritization, rescue/repair validation).
//!
//! Everything has a sensible default so existing TOMLs without a
//! `[routing_constraints]` table keep working unchanged. Env vars (the prior
//! interface) remain as runtime *overrides* — useful for benchmark sweeps
//! and the `fast_loop.py` knobs — but the TOML is now the canonical place
//! to record a board's permanent routing intent.

use serde::Deserialize;

#[derive(Debug, Clone, Default, Deserialize)]
pub struct RoutingConstraints {
    #[serde(default)]
    pub endpoint_access: EndpointAccessConstraints,
    #[serde(default)]
    pub diff_pair: DiffPairConstraints,
    #[serde(default)]
    pub topology: TopologyConstraints,
    #[serde(default)]
    pub validation: ValidationConstraints,
    #[serde(default)]
    pub layer_assignment: LayerAssignmentConstraints,
}

/// Pin-access oracle controls. The oracle generates per-pad escape access
/// nodes only in directions clear of foreign pads on every spanned layer;
/// each candidate must sit at least `safety_margin_mm` short of the nearest
/// blocker so a via at the access point still has room.
#[derive(Debug, Clone, Deserialize)]
pub struct EndpointAccessConstraints {
    #[serde(default = "EndpointAccessConstraints::default_enabled")]
    pub enabled: bool,
    #[serde(default = "EndpointAccessConstraints::default_safety_margin_mm")]
    pub safety_margin_mm: f64,
    #[serde(default = "EndpointAccessConstraints::default_max_ray_mm")]
    pub max_ray_mm: f64,
}

impl EndpointAccessConstraints {
    fn default_enabled() -> bool {
        true
    }
    fn default_safety_margin_mm() -> f64 {
        0.075
    }
    fn default_max_ray_mm() -> f64 {
        2.5
    }
}

impl Default for EndpointAccessConstraints {
    fn default() -> Self {
        Self {
            enabled: Self::default_enabled(),
            safety_margin_mm: Self::default_safety_margin_mm(),
            max_ray_mm: Self::default_max_ray_mm(),
        }
    }
}

/// Differential-pair routing controls. `coupling_strength` is the
/// reference-bias soft reward applied to N-side A* edges that run parallel
/// to the already-routed P-side at the requested pair gap; on the current
/// kehVM board this is empirically a no-op (any value 0.15-0.35 produces
/// byte-identical router output) but kept as a knob for boards where it
/// might help. `twin_enabled` re-enables the geometric-mirror N-side path
/// (with via replication and `via_fits_at` validation) — default off until
/// it produces measurable wins.
#[derive(Debug, Clone, Deserialize)]
pub struct DiffPairConstraints {
    #[serde(default = "DiffPairConstraints::default_coupling_enabled")]
    pub coupling_enabled: bool,
    #[serde(default = "DiffPairConstraints::default_coupling_strength")]
    pub coupling_strength: f64,
    #[serde(default = "DiffPairConstraints::default_twin_enabled")]
    pub twin_enabled: bool,
}

impl DiffPairConstraints {
    fn default_coupling_enabled() -> bool {
        true
    }
    fn default_coupling_strength() -> f64 {
        0.35
    }
    fn default_twin_enabled() -> bool {
        false
    }
}

impl Default for DiffPairConstraints {
    fn default() -> Self {
        Self {
            coupling_enabled: Self::default_coupling_enabled(),
            coupling_strength: Self::default_coupling_strength(),
            twin_enabled: Self::default_twin_enabled(),
        }
    }
}

/// Topology-based net classification thresholds for routing priority.
/// "Filter island" = short discrete-to-IC connection (e.g., AVDD33_FILT
/// from inductor to BGA pin). "Long traversal" = 2-pin control net
/// crossing most of the board (e.g., HDD_LED_N from SoC to front-panel
/// header).
///
/// Both are detection thresholds; they affect `branch_difficulty_score`
/// for guide-reservation ordering. Empirically neither classification
/// has moved the benchmark on the current board because guide
/// reservation is a soft cost; the real fixes are filter-island Steiner
/// (gap #5) and per-net layer assignment (this constraint database
/// extended) respectively.
#[derive(Debug, Clone, Deserialize)]
pub struct TopologyConstraints {
    #[serde(default = "TopologyConstraints::default_filter_island_max_pins")]
    pub filter_island_max_pins: usize,
    #[serde(default = "TopologyConstraints::default_filter_island_max_span_mm")]
    pub filter_island_max_span_mm: f64,
    #[serde(default = "TopologyConstraints::default_long_traversal_min_span_mm")]
    pub long_traversal_min_span_mm: f64,
}

impl TopologyConstraints {
    fn default_filter_island_max_pins() -> usize {
        3
    }
    fn default_filter_island_max_span_mm() -> f64 {
        3.0
    }
    fn default_long_traversal_min_span_mm() -> f64 {
        25.0
    }
}

impl Default for TopologyConstraints {
    fn default() -> Self {
        Self {
            filter_island_max_pins: Self::default_filter_island_max_pins(),
            filter_island_max_span_mm: Self::default_filter_island_max_span_mm(),
            long_traversal_min_span_mm: Self::default_long_traversal_min_span_mm(),
        }
    }
}

/// Pre-commit validation gates for rescue/repair candidates. When
/// `rescue_geometry_validation` is true, candidates run through
/// `candidate_geometry_collision` (catches via-on-track, via-on-via,
/// via-on-pad, trace-on-pad collisions) before being committed.
/// Disabling it makes scores worse — confirmed empirically.
#[derive(Debug, Clone, Deserialize)]
pub struct ValidationConstraints {
    #[serde(default = "ValidationConstraints::default_rescue_geometry_validation")]
    pub rescue_geometry_validation: bool,
}

impl ValidationConstraints {
    fn default_rescue_geometry_validation() -> bool {
        true
    }
}

impl Default for ValidationConstraints {
    fn default() -> Self {
        Self {
            rescue_geometry_validation: Self::default_rescue_geometry_validation(),
        }
    }
}

/// Auto layer-assignment heuristics. The default is topology-driven and
/// requires no per-board TOML.
///
/// On boards with three or more signal layers (e.g., kehVM's F.Cu/In1.Cu/
/// B.Cu), differential-pair nets get a small DISCOUNT on inner signal
/// layers so their long traversal segments prefer staying on the middle
/// channel rather than escaping to B.Cu. This frees B.Cu for single-ended
/// cross-board control nets (e.g., HDD_LED_N going from SoC to front-panel
/// header) that would otherwise lose the corridor battle.
///
/// The earlier "penalise F.Cu" approach was wrong: it broke BGA fanouts
/// that need F.Cu for the microvia escape. Discounting an inner layer
/// instead doesn't disturb fanouts because A* still picks the cheap-via
/// path; it just makes the long-traversal segment prefer the discounted
/// layer over B.Cu.
///
/// Boards with non-standard stackups can override the discounted layer
/// name and the discount factor in TOML.
#[derive(Debug, Clone, Deserialize)]
pub struct LayerAssignmentConstraints {
    #[serde(default = "LayerAssignmentConstraints::default_auto_assign")]
    pub auto_assign: bool,
    /// Inner signal-layer name that diff-pair nets prefer for long
    /// traversal. Default "In1.Cu" (the middle signal layer on a
    /// 6-layer stackup). Empty string disables the discount.
    #[serde(default = "LayerAssignmentConstraints::default_diff_pair_inner_layer")]
    pub diff_pair_inner_layer: String,
    /// Multiplier applied to the inner-layer trace cost for diff-pair
    /// nets. < 1.0 makes A* prefer the inner layer; > 1.0 reverses to
    /// the previous (broken) avoidance behaviour. Default 0.7 = 30%
    /// discount.
    #[serde(default = "LayerAssignmentConstraints::default_diff_pair_inner_discount")]
    pub diff_pair_inner_discount: f64,
    /// Optional layer override for the NEGATIVE side of a diff pair.
    /// When set, N-side nets discount this layer instead of the global
    /// `diff_pair_inner_layer`. The P-side keeps the original discount.
    /// This splits the pair across layers to relieve escape contention
    /// at fine-pitch BGAs (HSDP escape pattern). When None, both P and
    /// N share the same discount as before (no behavior change).
    #[serde(default)]
    pub diff_pair_n_layer_override: Option<String>,
    /// Discount applied to `diff_pair_n_layer_override` for N-side.
    /// Required when `diff_pair_n_layer_override` is Some, ignored
    /// otherwise. Default 0.7 matches the P-side default.
    #[serde(default)]
    pub diff_pair_n_layer_discount: Option<f64>,
}

impl LayerAssignmentConstraints {
    fn default_auto_assign() -> bool {
        true
    }
    fn default_diff_pair_inner_layer() -> String {
        "In1.Cu".to_string()
    }
    fn default_diff_pair_inner_discount() -> f64 {
        0.7
    }
}

impl Default for LayerAssignmentConstraints {
    fn default() -> Self {
        Self {
            auto_assign: Self::default_auto_assign(),
            diff_pair_inner_layer: Self::default_diff_pair_inner_layer(),
            diff_pair_inner_discount: Self::default_diff_pair_inner_discount(),
            diff_pair_n_layer_override: None,
            diff_pair_n_layer_discount: None,
        }
    }
}

impl RoutingConstraints {
    /// Apply environment-variable overrides on top of the TOML-derived
    /// defaults. Each override is of the form: if the env var is set and
    /// parses to a valid value, it wins; otherwise the existing field is
    /// preserved. This keeps every benchmark-sweep workflow that sets env
    /// vars working unchanged while making TOML the canonical source.
    pub fn apply_env_overrides(mut self) -> Self {
        // Helpers: read env var, treat "0"/"false" as false, "1"/"true" as
        // true, missing as None.
        fn env_bool(key: &str) -> Option<bool> {
            std::env::var(key)
                .ok()
                .map(|v| !matches!(v.as_str(), "0" | "false" | "FALSE" | "False"))
        }
        fn env_f64(key: &str) -> Option<f64> {
            std::env::var(key).ok().and_then(|v| v.parse().ok())
        }

        if let Some(v) = env_bool("ROUTER_ENDPOINT_ACCESS") {
            self.endpoint_access.enabled = v;
        }
        if let Some(v) = env_bool("DIFF_PAIR_COUPLING") {
            self.diff_pair.coupling_enabled = v;
        }
        if let Some(v) = env_f64("DIFF_PAIR_COUPLING_STRENGTH") {
            self.diff_pair.coupling_strength = v;
        }
        if let Some(v) = env_bool("DIFF_PAIR_TWIN") {
            self.diff_pair.twin_enabled = v;
        }
        if let Some(v) = env_bool("KVM_RESCUE_GEOMETRY_VALIDATION") {
            self.validation.rescue_geometry_validation = v;
        }

        self
    }
}

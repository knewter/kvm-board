pub(crate) fn final_geometry_sanitizer_enabled() -> bool {
    std::env::var("KVM_FINAL_GEOMETRY_SANITIZER")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn final_via_track_sweep_enabled() -> bool {
    std::env::var("KVM_FINAL_VIA_TRACK_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn final_trace_pad_sweep_enabled() -> bool {
    std::env::var("KVM_FINAL_TRACE_PAD_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn post_rescue_trace_via_sweep_enabled() -> bool {
    std::env::var("KVM_POST_RESCUE_TRACE_VIA_SWEEP")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn rescue_proxy_score_guard_enabled() -> bool {
    std::env::var("KVM_RESCUE_PROXY_SCORE_GUARD")
        .map(|value| value != "0")
        .unwrap_or(false)
}

/// Backward-compatible wrapper for places where the routing config isn't
/// in scope. Reads the env var directly; unmigrated call sites will pick
/// up the same default behaviour. New code should consult
/// `config.constraints.validation.rescue_geometry_validation` instead.
pub(crate) fn rescue_geometry_validation_enabled() -> bool {
    std::env::var("KVM_RESCUE_GEOMETRY_VALIDATION")
        .map(|value| value != "0")
        .unwrap_or(true)
}

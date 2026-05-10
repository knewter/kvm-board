//! Per-round JSON summary for Phase 4 Layer B.
//!
//! Each round writes `/tmp/pcb-engine-phase4b-<pid>/round-<N>-summary.json`
//! so the sweep harness can read structured metrics without log-grepping.

use serde::{Deserialize, Serialize};
use std::path::Path;

/// Top-level summary emitted at the end of each Phase 4 routing round.
///
/// Timing semantics: `elapsed_ms` starts at the top of the round loop
/// iteration (immediately before the round-0 parallel search or the
/// single-threaded `route_design_v2` call) and ends after DRC has
/// returned and hints for the next round have been selected.  It
/// therefore includes routing + PCB export + kicad-cli DRC + hint
/// selection, but NOT world rollback (which happens before the next
/// round's timer starts).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoundSummary {
    /// 0-based round index.
    pub round: usize,
    /// Wall-clock ms from round start (see timing note above).
    pub elapsed_ms: u64,
    /// Router-level result counts.
    pub result: ResultStats,
    /// kicad-cli DRC counts (all zeros when kicad-cli is unavailable).
    pub drc: DrcStats,
    /// Hint counts computed at the END of this round for use in round+1.
    ///
    /// For round 0: reflects hints generated from round 0's DRC result,
    /// i.e. what the router will see in round 1.  For round N≥1: same
    /// pattern — reflects hints computed after this round's DRC.
    pub hints: HintStats,
    /// Nets that exhausted the rescue budget during this round's routing.
    pub rescue_budget_hits: Vec<String>,
}

/// Router-level outcome counts.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResultStats {
    pub routes: usize,
    pub vias: usize,
    pub failed_count: usize,
    pub failed_nets: Vec<String>,
}

/// kicad-cli DRC violation counts.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrcStats {
    pub shorts: usize,
    pub unconnected: usize,
    /// Raw `other_violations` count before noise filtering.
    pub other_raw: usize,
    /// Other-violation count REMAINING after the DRC filter dropped noise
    /// (e.g., annular_width within 0.02mm of rule). Equals
    /// `raw.other_violations - filtered_reasons.len()`. Smaller = cleaner
    /// signal. Phase 4.9 gate: kvm round 0 should have other_filtered < 300.
    pub other_filtered: usize,
}

/// Hint-budget statistics.  All counts are 0 when DRC is unavailable.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HintStats {
    /// Total guided-rescue candidates built before budget cap.
    pub guided_emitted: usize,
    /// Guided-rescue hints actually kept (after dedup + budget).
    pub guided_kept: usize,
    /// Total short-repair candidates built before budget cap.
    pub short_emitted: usize,
    /// Short-repair hints kept.
    pub short_kept: usize,
    /// Total direct-patch candidates built before budget cap.
    pub direct_emitted: usize,
    /// Direct-patch hints kept.
    pub direct_kept: usize,
    /// Total net-component-patch candidates built before budget cap.
    pub net_comp_emitted: usize,
    /// Net-component-patch hints kept.
    pub net_comp_kept: usize,
    /// Number of unique hints recorded in `HintHistory` after this round.
    pub history_size: usize,
}

impl RoundSummary {
    /// Write this summary as pretty-printed JSON to `dir/round-<N>-summary.json`.
    ///
    /// Creates `dir` (and parents) if it does not exist.
    pub fn write_to(&self, dir: &Path) -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(format!("round-{}-summary.json", self.round));
        let text = serde_json::to_string_pretty(self)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        std::fs::write(path, text)
    }
}

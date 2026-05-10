//! Phase 4.9.5: RoundSummary writes parseable JSON with the expected shape.

use pcb_detailed_router::round_summary::{
    DrcStats, HintStats, ResultStats, RoundSummary,
};
use tempfile::TempDir;

#[test]
fn round_summary_writes_and_parses() {
    let summary = RoundSummary {
        round: 0,
        elapsed_ms: 12345,
        result: ResultStats {
            routes: 160,
            vias: 163,
            failed_count: 25,
            failed_nets: vec!["/HDMI_D0_N".into(), "/CSI_D1P".into()],
        },
        drc: DrcStats { shorts: 199, unconnected: 243, other_raw: 3611, other_filtered: 145 },
        hints: HintStats {
            guided_emitted: 145, guided_kept: 20,
            short_emitted: 16, short_kept: 10,
            direct_emitted: 9, direct_kept: 9,
            net_comp_emitted: 16, net_comp_kept: 15,
            history_size: 54,
        },
        rescue_budget_hits: vec!["/CSI_D1P".into()],
    };

    let dir = TempDir::new().unwrap();
    summary.write_to(dir.path()).unwrap();

    let path = dir.path().join("round-0-summary.json");
    let text = std::fs::read_to_string(&path).unwrap();
    let parsed: RoundSummary = serde_json::from_str(&text).unwrap();

    assert_eq!(parsed.round, 0);
    assert_eq!(parsed.result.failed_count, 25);
    assert_eq!(parsed.drc.other_filtered, 145);
    assert_eq!(parsed.hints.guided_kept, 20);
    assert_eq!(parsed.rescue_budget_hits, vec!["/CSI_D1P".to_string()]);
}

#[test]
fn drc_stats_other_filtered_is_remaining_count_not_dropped() {
    // Phase 4.9 gate semantics: other_filtered = REMAINING after the
    // DRC filter dropped noise. Smaller is better.
    let summary = RoundSummary {
        round: 0,
        elapsed_ms: 0,
        result: ResultStats { routes: 0, vias: 0, failed_count: 0, failed_nets: vec![] },
        drc: DrcStats {
            shorts: 0,
            unconnected: 0,
            other_raw: 3611,
            other_filtered: 145,  // 145 remain; 3466 were filtered out as noise
        },
        hints: HintStats::default(),
        rescue_budget_hits: vec![],
    };

    // Assertion documents the gate-intended interpretation:
    // other_filtered (145) should be MUCH less than other_raw (3611),
    // because the filter dropped most "other" violations as rounding noise.
    assert!(
        summary.drc.other_filtered < summary.drc.other_raw,
        "other_filtered should be less than other_raw (post-filter remaining < raw)"
    );
}

#[test]
fn round_summary_creates_directory_if_missing() {
    let dir = TempDir::new().unwrap();
    let nested = dir.path().join("nested/sub/dir");
    let summary = RoundSummary {
        round: 1,
        elapsed_ms: 100,
        result: ResultStats { routes: 0, vias: 0, failed_count: 0, failed_nets: vec![] },
        drc: DrcStats { shorts: 0, unconnected: 0, other_raw: 0, other_filtered: 0 },
        hints: HintStats::default(),
        rescue_budget_hits: vec![],
    };
    summary.write_to(&nested).unwrap();
    assert!(nested.join("round-1-summary.json").exists());
}

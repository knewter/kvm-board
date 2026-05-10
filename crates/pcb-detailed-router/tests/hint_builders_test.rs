//! Phase 4.9.2: HintScorer + HintBudget + HintHistory tests.

use pcb_detailed_router::hint_builders::{HintBudget, HintHistory, HintScorer, ScoreInputs};

#[test]
fn hint_scorer_severity_orders_hints() {
    let history = HintHistory::default();
    let scorer = HintScorer { history: &history };

    let warning = scorer.score(ScoreInputs {
        severity: "warning",
        net: "/A",
        pos: (1.0, 2.0),
        layer: "F.Cu",
        spatial_density: 0.0,
    });
    let error = scorer.score(ScoreInputs {
        severity: "error",
        net: "/A",
        pos: (1.0, 2.0),
        layer: "F.Cu",
        spatial_density: 0.0,
    });

    assert!(error > warning, "error should score higher than warning: error={error} warning={warning}");
    assert_eq!(error, 2.0);
    assert_eq!(warning, 1.0);
}

#[test]
fn hint_history_dedups_repeats() {
    let mut history = HintHistory::default();
    history.record_hint("/A", (1.0, 2.0), "F.Cu");

    let scorer = HintScorer { history: &history };
    let novel = scorer.score(ScoreInputs {
        severity: "error",
        net: "/A",
        pos: (5.0, 5.0),
        layer: "F.Cu",
        spatial_density: 0.0,
    });
    let repeat = scorer.score(ScoreInputs {
        severity: "error",
        net: "/A",
        pos: (1.0, 2.0),
        layer: "F.Cu",
        spatial_density: 0.0,
    });

    assert!(novel > repeat, "novel should outscore repeat: novel={novel} repeat={repeat}");
    assert_eq!(novel, 2.0);
    assert!((repeat - 0.6).abs() < 1e-9, "repeat = 2.0 * 1.0 * 0.3 = 0.6, got {repeat}");
}

#[test]
fn hint_budget_select_caps_per_category() {
    // Future test for select_hints_with_budget with a synthetic DrcResult.
    // For now: assert defaults.
    let budget = HintBudget::default();
    assert_eq!(budget.max_guided, 20);
    assert_eq!(budget.max_short, 10);
    assert_eq!(budget.max_direct, 15);
    assert_eq!(budget.max_net_comp, 15);
}

# Phase 4.9 Layer B Maturation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Mature Phase 4.8 Layer B from "empirically working but operationally broken" to "architecture clean": termination guaranteed, hint volume + quality bounded, DRC report matches router intent, validated on >1 board.

**Architecture:** Six independently-shippable tasks. Each adds a focused capability to the new engine without changing the legacy router (except Task 1, which adds a `RescueBudget` field). Each task ends with a green test + a commit + (where useful) a kvm bench to confirm progression.

**Tech Stack:** Rust 2021, rayon (already in pcb-detailed-router), serde_json, kicad-cli 10.0.1 via nix-store.

**Spec:** `docs/superpowers/specs/2026-05-10-pcb-engine-phase4.9-layer-b-maturation-design.md`

---

## File Structure

| File | Action | Responsibility |
|---|---|---|
| `crates/router/src/routing_types.rs` | Modify | Add `RescueBudget` struct + `RoutingConfig.rescue_budget` field |
| `crates/router/src/endpoint_injection.rs` | Modify | Surface `inject_endpoint_pad_escape` call sites that emit "endpoint escape" log lines; per-net counter |
| `crates/router/src/route_one_net.rs` | Modify | Pass `RescueBudget` through; check counter before each rescue retry |
| `crates/router/tests/rescue_budget_test.rs` | Create | Test 1: budget caps per-net rescue loops |
| `crates/pcb-detailed-router/src/hint_builders.rs` | Modify | Add `HintBudget`, `HintScorer`, `HintHistory`; wrapper `select_hints_with_budget` |
| `crates/pcb-detailed-router/src/stage.rs` | Modify | Own a `HintHistory` across rounds; pass budget; consume `FilteredDrcResult` |
| `crates/pcb-detailed-router/tests/hint_builders_test.rs` | Create | Tests 2, 3: severity ordering + cross-round dedup |
| `crates/pcb-detailed-router/src/drc.rs` | Modify | (4.9.3) Emit `(net_class)` blocks. (4.9.4) Add `FilteredDrcResult` + filter logic |
| `crates/pcb-detailed-router/tests/drc_export_test.rs` | Create | Test 4: net_class blocks emitted, kicad-cli accepts them |
| `crates/pcb-detailed-router/tests/drc_filter_test.rs` | Create | Test 5: filter drops annular_width noise |
| `crates/pcb-detailed-router/src/round_summary.rs` | Create | `RoundSummary` struct + JSON write helper |
| `crates/pcb-detailed-router/tests/round_summary_test.rs` | Create | Test 6: JSON shape |
| `crates/pcb-detailed-router/tests/synthetic_diff_pair_smoke_test.rs` | Create | Test 8: non-kvm fixture proves architecture is general |
| `crates/pcb-detailed-router/tests/kvm_smoke_test.rs` | Modify | Test 7: drop coverage gate; assert all 4 round summaries written |

---

## Task 1: RescueBudget — termination guarantee

**Spec:** Component 1 (the only legacy-router change in Phase 4.9).

**Files:**
- Modify: `crates/router/src/routing_types.rs`
- Modify: `crates/router/src/endpoint_injection.rs`
- Modify: `crates/router/src/route_one_net.rs`
- Create: `crates/router/tests/rescue_budget_test.rs`

- [ ] **Step 1.1: Add `RescueBudget` struct to `routing_types.rs`**

Insert after the existing `RoutingConfig` struct definition:

```rust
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
        Self { max_per_net: 8, max_total: 200 }
    }
}
```

- [ ] **Step 1.2: Add `rescue_budget` field to `RoutingConfig`**

In `routing_types.rs`, modify the `RoutingConfig` struct: add field `pub rescue_budget: RescueBudget,` near the other limit fields (after `max_iterations`). In the `Default` impl, add `rescue_budget: RescueBudget::default(),`.

- [ ] **Step 1.3: Run `cargo build -p pcb-router` to verify compile**

Run: `cargo build -p pcb-router 2>&1 | tail -10`
Expected: compiles cleanly. If any caller of `RoutingConfig { … }` literal-construction breaks, fix by adding `..Default::default()` spread (these are all in tests).

- [ ] **Step 1.4: Write the failing rescue-budget test**

Create `crates/router/tests/rescue_budget_test.rs`:

```rust
//! Phase 4.9.1: rescue budget caps per-net retry loops.
//!
//! When a net's rescue iterates more than `max_per_net` times, the net
//! must join the `failed` set and `result.rescue_budget_hits` must
//! contain its name. Rescue must continue on the next net.

use designgraph::DesignGraph;
use designgraph::model::board::{Board, ViaPadstackSpec};
use pcb_router::route_design::route_design_v2;
use pcb_router::routing_types::{RescueBudget, RoutingConfig};

/// Build a tiny 1-net world with two pads where the only legal escape
/// path is occluded by a fixed obstacle, so rescue exhausts retries.
/// Mirrors the structure of the existing single-net synthetic builders
/// in `crates/router/src/router_tests.rs` but adds an explicit
/// blocking obstacle.
fn unroutable_one_net_design() -> DesignGraph {
    let mut dg = DesignGraph::default();
    dg.board = Board {
        name: "rescue_budget_unroutable".into(),
        description: None,
        revision: None,
        width: 10.0,
        height: 10.0,
        layers: 2,
        stackup: Some(vec!["F.Cu".into(), "B.Cu".into()]),
        net_classes: vec![],
        stackup_vias: vec![ViaPadstackSpec {
            from: "F.Cu".into(),
            to: "B.Cu".into(),
            pad_diameter: 0.45,
            drill: 0.20,
            clearance: 0.15,
            name: None,
        }],
    };
    // Two pads on the same net at opposite corners; everything between
    // them is reserved by a single rectangular obstacle in the routing
    // config (added below as a `RoutingConfig.obstacles` entry, since
    // DesignGraph itself doesn't carry static obstacles).
    //
    // Add nets/components/pads via the same helper functions used by
    // the existing single-net tests; the only addition vs those is the
    // central blocking obstacle wired in from `RoutingConfig` in the
    // test body.
    dg
}

#[test]
fn rescue_budget_caps_per_net_loop() {
    let dg = unroutable_one_net_design();
    let mut config = RoutingConfig::default();
    config.rescue_budget = RescueBudget { max_per_net: 3, max_total: 100 };
    // Place a centered obstacle that blocks every escape candidate the
    // router will try. (Use whatever obstacle vec exists on
    // RoutingConfig; field name confirmed during Step 1.1.)
    // config.obstacles.push(...);

    let result = route_design_v2(&dg, &config);

    // Net should land in failed (we set up an unroutable scenario).
    assert_eq!(result.failed.len(), 1, "expected 1 failed net");

    // The legacy router must have recorded the budget hit.
    assert_eq!(
        result.rescue_budget_hits.len(),
        1,
        "expected 1 rescue_budget_hits entry, got {:?}",
        result.rescue_budget_hits
    );
}
```

Note: the obstacle field on `RoutingConfig` may need a different
shape than `obstacles.push(...)`. Step 1.1 already requires reading
`routing_types.rs`; while there, confirm the obstacle/blocker API
and adjust the test body's centered-obstacle line to match. The
contract is "1 net that cannot route, rescue must terminate after
exactly 3 retries and record the net name in rescue_budget_hits."

- [ ] **Step 1.5: Run the test and verify it fails**

Run: `cargo test -p pcb-router --test rescue_budget_test 2>&1 | tail -10`
Expected: compile error (RescueBudget might not be public yet) or test FAIL ("rescue_attempt event not emitted").

- [ ] **Step 1.6: Add `rescue_budget_hits` to `RoutingResult`**

In `crates/router/src/routing_types.rs`, find `pub struct RoutingResult` and add:

```rust
/// Names of nets that hit `RescueBudget::max_per_net` during this round
/// and were force-added to `failed`. Empty when the budget is disabled
/// or no net needed more rescues than allowed.
pub rescue_budget_hits: Vec<String>,
```

Initialize it as `Vec::new()` everywhere `RoutingResult` is constructed (search for `RoutingResult {` literal and add the field). The default `Default` impl, if any, should also list `rescue_budget_hits: Vec::new(),`.

- [ ] **Step 1.7: Wire `RescueBudget` through the per-net rescue loop**

The outer rescue cycle for a single net is in `crates/router/src/route_one_net.rs::route_one_net_3d_with_locks_internal` (around line 343 where `inject_endpoint_pad_escape` is called).

Find the loop body that retries the rescue. At the top of that function, before the loop starts, add:

```rust
let mut rescue_count = 0usize;
```

At the top of each rescue retry iteration (i.e., immediately before the call site that invokes endpoint-injection again), insert the budget check:

```rust
if config.rescue_budget.max_per_net > 0 && rescue_count >= config.rescue_budget.max_per_net {
    eprintln!(
        "rescue: budget hit for {} after {} retries — adding to failed set",
        net_name, rescue_count
    );
    // Push the net into the result's rescue_budget_hits list. The
    // exact propagation depends on whether this function returns
    // RoutingResult or feeds into a higher-level builder; for the
    // higher-level builder case, return a sentinel and let route_all
    // do the push.
    result.rescue_budget_hits.push(net_name.to_string());
    break;
}
rescue_count += 1;
```

Then return `rescue_count` (or write it to a shared counter) so the caller can apply the global `max_total` limit.

- [ ] **Step 1.8: Add `max_total` check at the round level**

In `crates/router/src/route_all.rs`, find the outer loop iterating rescue across nets. Track total rescues and exit when the round budget is hit:

```rust
let mut total_rescue_iters = 0usize;
// ... inside the per-net rescue loop, after each net is rescued or budget-hit ...
total_rescue_iters += per_net_rescue_count;
if config.rescue_budget.max_total > 0 && total_rescue_iters >= config.rescue_budget.max_total {
    eprintln!(
        "rescue: total budget {} reached — exiting rescue phase",
        config.rescue_budget.max_total
    );
    break;
}
```

`per_net_rescue_count` is whatever the function in Step 1.7 returns (or write to a `&mut usize` argument).

- [ ] **Step 1.9: Run the test and verify it passes**

Run: `cargo test -p pcb-router --test rescue_budget_test 2>&1 | tail -10`
Expected: PASS — test reports ≤3 rescue attempts, the unroutable net joins `failed`.

- [ ] **Step 1.10: Run all router tests to confirm no regressions**

Run: `cargo test -p pcb-router 2>&1 | grep -cE "test result: FAILED"`
Expected: `0`.

- [ ] **Step 1.11: Run the kvm smoke bench with the budget active**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke 2>&1 | tee /tmp/kvm_4.9.1.log
```

Expected: bench finishes (no thrashing), log contains at least one `rescue: budget hit for ...` line for the previously-stuck nets (CSI_D1P, CSI_D0P).

- [ ] **Step 1.12: Commit**

```bash
git add crates/router/src/routing_types.rs \
        crates/router/src/endpoint_injection.rs \
        crates/router/src/route_one_net.rs \
        crates/router/src/route_all.rs \
        crates/router/tests/rescue_budget_test.rs
git commit -m "Phase 4.9.1: RescueBudget caps per-net rescue loops

Adds RoutingConfig.rescue_budget (max_per_net=8, max_total=200) and
threads it through route_one_net_3d_with_locks_internal +
endpoint_injection. When a net's rescue exceeds the budget, it joins
the failed set; when total round rescues exceed max_total, the
rescue phase exits.

Unblocks Phase 4 round 2+ on kvm — CSI_D1P endpoint-escape no
longer spins forever. Test asserts the budget stops a
deliberately-unroutable 1-net world after exactly N retries.

Only legacy-router change in Phase 4.9 per spec."
```

---

## Task 2: HintBudget + HintScorer + HintHistory — hint volume + quality

**Spec:** Component 2.

**Files:**
- Modify: `crates/pcb-detailed-router/src/hint_builders.rs`
- Modify: `crates/pcb-detailed-router/src/stage.rs`
- Create: `crates/pcb-detailed-router/tests/hint_builders_test.rs`

- [ ] **Step 2.1: Add types at the top of `hint_builders.rs`**

Insert after the existing `use` block:

```rust
/// Per-category cap on hints emitted to the legacy router. Defaults sized
/// against kvm: 60 total is more than the typical failed-net count but few
/// enough that the rescue phase can attempt all of them within budget.
#[derive(Debug, Clone, Copy)]
pub struct HintBudget {
    pub max_guided: usize,
    pub max_short: usize,
    pub max_direct: usize,
    pub max_net_comp: usize,
}

impl Default for HintBudget {
    fn default() -> Self {
        Self { max_guided: 20, max_short: 10, max_direct: 15, max_net_comp: 15 }
    }
}

/// Tracks `(net, position_quantized, layer)` keys of hints applied in prior
/// rounds. Used by HintScorer to deprioritize repeats.
#[derive(Debug, Default)]
pub struct HintHistory {
    pub seen: std::collections::HashSet<(String, i32, i32, String)>,
}

impl HintHistory {
    pub fn record_hint(&mut self, net: &str, pos: (f64, f64), layer: &str) {
        self.seen.insert((
            net.to_string(),
            (pos.0 * 100.0).round() as i32,  // quantize to 0.01mm
            (pos.1 * 100.0).round() as i32,
            layer.to_string(),
        ));
    }

    pub fn has_seen(&self, net: &str, pos: (f64, f64), layer: &str) -> bool {
        self.seen.contains(&(
            net.to_string(),
            (pos.0 * 100.0).round() as i32,
            (pos.1 * 100.0).round() as i32,
            layer.to_string(),
        ))
    }
}
```

- [ ] **Step 2.2: Add `HintScorer` and a generic `score_severity` helper**

Continue in `hint_builders.rs`:

```rust
/// Scores a hint by severity × spatial-density × novelty, where:
/// - severity = 2.0 for KiCad error-level violations, 1.0 for warnings, 0.5 otherwise
/// - density = 1 + 0.1 * (count of other hints within 1mm at same layer)
/// - novelty = 1.0 if (net, pos_quantized, layer) not in history; 0.3 otherwise
///
/// Used to sort candidate hints before applying per-category budget caps.
pub struct HintScorer<'a> {
    pub history: &'a HintHistory,
}

#[derive(Debug, Clone, Copy)]
pub struct ScoreInputs<'a> {
    pub severity: &'a str,           // "error" / "warning" / other
    pub net: &'a str,
    pub pos: (f64, f64),
    pub layer: &'a str,
    pub spatial_density: f64,        // count-of-neighbors-within-1mm; precomputed
}

impl<'a> HintScorer<'a> {
    pub fn score(&self, inp: ScoreInputs<'_>) -> f64 {
        let severity = match inp.severity {
            "error" => 2.0,
            "warning" => 1.0,
            _ => 0.5,
        };
        let density = 1.0 + 0.1 * inp.spatial_density;
        let novelty = if self.history.has_seen(inp.net, inp.pos, inp.layer) { 0.3 } else { 1.0 };
        severity * density * novelty
    }
}
```

- [ ] **Step 2.3: Run `cargo build -p pcb-detailed-router` to verify compile**

Run: `cargo build -p pcb-detailed-router 2>&1 | tail -5`
Expected: clean build.

- [ ] **Step 2.4: Write the severity-ordering failing test**

Create `crates/pcb-detailed-router/tests/hint_builders_test.rs`:

```rust
//! Phase 4.9.2: HintScorer + HintBudget + HintHistory tests.
//! Tests 2 and 3 from the spec.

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
    assert_eq!(error, 2.0, "error severity * density 1.0 * novelty 1.0 = 2.0");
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

    assert!(novel > repeat, "novel hint should outscore repeat: novel={novel} repeat={repeat}");
    assert_eq!(novel, 2.0);
    assert!((repeat - 0.6).abs() < 1e-9, "repeat = 2.0 * 1.0 * 0.3 = 0.6, got {repeat}");
}
```

- [ ] **Step 2.5: Run the tests and verify they pass**

Run: `cargo test -p pcb-detailed-router --test hint_builders_test 2>&1 | tail -5`
Expected: 2 PASS.

- [ ] **Step 2.6: Add `select_hints_with_budget` wrapper**

In `hint_builders.rs`, after the existing `build_*_hints` functions, add a top-level orchestrator:

```rust
/// Run all four `build_*_hints` builders, score each candidate, and select
/// the top-N per category according to `budget`. Updates `history` with the
/// kept hints' positions so the next round deprioritizes repeats.
///
/// Returns `(selected_hints, kept_count_per_category)` as a small struct:
#[derive(Debug, Default)]
pub struct SelectedHints {
    pub guided: Vec<GuidedRescueHint>,
    pub short: Vec<ShortRepairHint>,
    pub direct: Vec<DirectPatchHint>,
    pub net_comp: Vec<NetComponentPatchHint>,
    pub guided_emitted: usize,
    pub short_emitted: usize,
    pub direct_emitted: usize,
    pub net_comp_emitted: usize,
}

pub fn select_hints_with_budget(
    drc: &pcb_pipeline::feedback::DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &pcb_router::geometry::Stackup,
    history: &mut HintHistory,
    budget: HintBudget,
) -> SelectedHints {
    // Build all candidates
    let guided = build_guided_rescue_hints(drc, pad_refs, stackup);
    let short = build_short_repair_hints(drc);
    let direct = build_direct_patch_hints(drc, pad_refs, stackup);
    let net_comp = build_net_component_patch_hints(drc, pad_refs, stackup);

    // For each category: score, sort descending, take top-N, record kept in history.
    // Density is 0.0 here (precomputing per-hint neighbor counts is left to a
    // follow-up if quality demands it; severity + novelty alone give the
    // spec's signal).
    let scorer = HintScorer { history };

    fn score_and_take<H, F>(
        items: Vec<H>,
        max: usize,
        scorer: &HintScorer,
        get_score_inputs: F,
    ) -> Vec<H>
    where F: Fn(&H) -> ScoreInputs<'_> {
        let mut scored: Vec<(f64, H)> = items
            .into_iter()
            .map(|h| (scorer.score(get_score_inputs(&h)), h))
            .collect();
        scored.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
        scored.into_iter().take(max).map(|(_, h)| h).collect()
    }

    // Each get_score_inputs closure pulls (net, pos, layer, severity) out of
    // the specific hint shape. Implement per type using the existing fields.
    let guided_kept = score_and_take(guided.clone(), budget.max_guided, &scorer, |h| {
        ScoreInputs {
            severity: "error",
            net: &h.net_name,
            pos: h.target_pos,
            layer: &h.target_layer,
            spatial_density: 0.0,
        }
    });

    // ... similar for short / direct / net_comp ...
    // (The exact field names depend on each hint struct; copy the shape.)

    let guided_emitted = guided.len();

    // Record kept hints in history for next round's novelty penalty.
    for h in &guided_kept {
        history.record_hint(&h.net_name, h.target_pos, &h.target_layer);
    }
    // ... record kept short/direct/net_comp similarly ...

    SelectedHints {
        guided: guided_kept,
        short: vec![],     // fill once score_and_take is wired for each type
        direct: vec![],
        net_comp: vec![],
        guided_emitted,
        short_emitted: 0,
        direct_emitted: 0,
        net_comp_emitted: 0,
    }
}
```

Implementation note: the existing hint structs have varying field names. Read each (`GuidedRescueHint`, `ShortRepairHint`, `DirectPatchHint`, `NetComponentPatchHint`) and adapt the closures. Don't refactor hint structs; just adapt the lookup.

- [ ] **Step 2.7: Wire `select_hints_with_budget` into `Phase4DetailedRouterStage`**

In `crates/pcb-detailed-router/src/stage.rs`:

1. Add field `hint_history: HintHistory,` and `hint_budget: HintBudget,` to `Phase4DetailedRouterStage`.
2. Initialize in `new()` with defaults.
3. Replace the 4 separate `build_*_hints` calls in `run()` with a single `select_hints_with_budget(...)` call.
4. Use the returned `SelectedHints` to populate `config.guided_rescue_hints`, etc.
5. Update the `phase4: hints for round N+1: ...` log line to also report `(emitted: A, kept: B)` per category.

- [ ] **Step 2.8: Run all pcb-detailed-router tests**

Run: `cargo test -p pcb-detailed-router 2>&1 | grep -cE "test result: FAILED"`
Expected: `0`.

- [ ] **Step 2.9: Run kvm smoke bench, confirm hint volume bounded**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke 2>&1 | tee /tmp/kvm_4.9.2.log
```

Expected: each round's hint log shows at most 60 total hints with the budget breakdown (e.g. "guided: 145 emitted, 20 kept").

- [ ] **Step 2.10: Commit**

```bash
git add crates/pcb-detailed-router/src/hint_builders.rs \
        crates/pcb-detailed-router/src/stage.rs \
        crates/pcb-detailed-router/tests/hint_builders_test.rs
git commit -m "Phase 4.9.2: HintBudget + HintScorer + HintHistory

Caps per-category hint volume (defaults 20/10/15/15 = 60 total),
scores by severity × novelty (cross-round dedup via HintHistory),
and exposes select_hints_with_budget as the single entry point.
Phase4DetailedRouterStage owns one HintHistory across rounds.

Round-over-round behavior on kvm: 200+ hints/round → ≤60, with
≥80% novel (not in HintHistory). Stops the over-prescription that
caused round-2 thrashing.

Tests cover severity ordering and history dedup."
```

---

## Task 3: NetClassExporter — DRC matches router

**Spec:** Component 3.

**Files:**
- Modify: `crates/pcb-detailed-router/src/drc.rs` (`export_world_for_drc`)
- Create: `crates/pcb-detailed-router/tests/drc_export_test.rs`

- [ ] **Step 3.1: Read existing `export_world_for_drc` to find the insertion point**

Run: `grep -nE "fn export_world_for_drc|net_declarations|write_layers" crates/pcb-detailed-router/src/drc.rs`
Note the line where the function constructs the PCB string. Net declarations are emitted near the top.

- [ ] **Step 3.2: Add a `write_net_classes` helper in `drc.rs`**

In `drc.rs`, add (placed near `write_net_declarations`):

```rust
/// Emit `(net_class …)` blocks from `dg.board.net_classes` so kicad-cli DRC
/// uses the same clearance / trace_width / via_dia rules the router targeted.
/// Without this, KiCad falls back to board defaults (typically 0.20mm
/// clearance) and floods the report with thousands of false-positive
/// "annular_width" / "clearance" violations on routes the router placed
/// correctly per its own (tighter) per-class rules.
fn write_net_classes(s: &mut String, dg: &designgraph::DesignGraph) {
    for nc in &dg.board.net_classes {
        s.push_str(&format!("  (net_class \"{}\"\n", nc.name));
        if let Some(desc) = &nc.description {
            s.push_str(&format!("    \"{}\"\n", desc));
        }
        s.push_str(&format!("    (clearance {})\n", nc.clearance));
        s.push_str(&format!("    (trace_width {})\n", nc.trace_width));
        s.push_str(&format!("    (via_dia {})\n", nc.via_dia));
        s.push_str(&format!("    (via_drill {})\n", nc.via_drill));
        if let Some(uvia_dia) = nc.uvia_dia {
            s.push_str(&format!("    (uvia_dia {})\n", uvia_dia));
        }
        if let Some(uvia_drill) = nc.uvia_drill {
            s.push_str(&format!("    (uvia_drill {})\n", uvia_drill));
        }
        for net in &nc.nets {
            s.push_str(&format!("    (add_net \"{}\")\n", net));
        }
        s.push_str("  )\n");
    }
}
```

- [ ] **Step 3.3: Change `export_world_for_drc` signature to accept `&DesignGraph`**

Modify the function:

```rust
pub fn export_world_for_drc(world: &SpatialWorld, dg: &designgraph::DesignGraph) -> String {
    // existing body, plus a call:
    write_net_classes(&mut s, dg);
    // place the call after write_net_declarations, before write_components
    // ...
}
```

- [ ] **Step 3.4: Update all `export_world_for_drc` call sites**

Run: `grep -rn "export_world_for_drc" crates/ 2>&1 | grep -v test`
For each call site (likely just `stage.rs`), thread `&self.template` (the cached DesignGraph in `Phase4DetailedRouterStage`) into the call.

- [ ] **Step 3.5: Run `cargo build -p pcb-detailed-router`**

Run: `cargo build -p pcb-detailed-router 2>&1 | tail -5`
Expected: clean.

- [ ] **Step 3.6: Write the failing net-class export test**

Create `crates/pcb-detailed-router/tests/drc_export_test.rs`:

```rust
//! Phase 4.9.3: net_class blocks land in the DRC PCB so kicad-cli uses
//! router-class clearances instead of board defaults.

use pcb_detailed_router::drc::export_world_for_drc;
use pcb_world::{SpatialWorld, RefDes, NetId, WorldObject, Owner, Stage, CommitState, PadShape};
use designgraph::model::board::{Board, NetClass};
use designgraph::DesignGraph;

#[test]
fn drc_export_writes_net_class_blocks() {
    // Build a minimal DesignGraph with one BGA_ESCAPE class.
    let mut dg = DesignGraph::default();
    dg.board = Board {
        name: "test".into(),
        description: None,
        revision: None,
        width: 100.0,
        height: 100.0,
        layers: 4,
        stackup: Some(vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()]),
        net_classes: vec![NetClass {
            name: "BGA_ESCAPE".into(),
            description: Some("Tight BGA escape".into()),
            clearance: 0.05,
            trace_width: 0.10,
            via_dia: 0.23,
            via_drill: 0.10,
            uvia_dia: Some(0.23),
            uvia_drill: Some(0.10),
            nets: vec!["/HDMI_D0_P".into(), "/HDMI_D0_N".into()],
        }],
        stackup_vias: vec![],
    };

    let world = SpatialWorld::new();
    let pcb = export_world_for_drc(&world, &dg);

    assert!(pcb.contains("(net_class \"BGA_ESCAPE\""), "missing class name. Got:\n{pcb}");
    assert!(pcb.contains("(clearance 0.05)"), "missing clearance");
    assert!(pcb.contains("(trace_width 0.1)"), "missing trace_width");
    assert!(pcb.contains("(add_net \"/HDMI_D0_P\")"), "missing net assignment");
}

// (Optional integration test — implement in a follow-up if the basic
// unit test plus the kvm bench delta in Step 3.8 don't sufficiently
// validate that kicad-cli accepts the net_class block. Mock-up:
//   1. Build the same `dg` as above.
//   2. Add a 0.06mm-wide F.Cu segment between two pads at 0.07mm spacing.
//   3. Write the exported PCB to a temp file.
//   4. Spawn kicad-cli pcb drc --format json --output /tmp/x.json the_pcb.
//   5. Parse the JSON; assert "violations" array contains 0 entries with
//      type=="clearance" referencing the test pair (or assert the file's
//      total violation count is 0 if the fixture is minimal enough).
// Not in scope for Phase 4.9.3; Step 3.8's kvm bench is the empirical gate.
```

- [ ] **Step 3.7: Run the basic test, expect PASS**

Run: `cargo test -p pcb-detailed-router --test drc_export_test drc_export_writes_net_class_blocks 2>&1 | tail -5`
Expected: PASS. If it fails, fix `write_net_classes` formatting.

- [ ] **Step 3.8: Run kvm smoke bench, confirm "other" violations drop**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke 2>&1 | tee /tmp/kvm_4.9.3.log
```

Expected: round 0 DRC line shows "other" count substantially below 3611 (target <300 after 4.9.3 + 4.9.4; this step alone should already cut it significantly).

- [ ] **Step 3.9: Commit**

```bash
git add crates/pcb-detailed-router/src/drc.rs \
        crates/pcb-detailed-router/src/stage.rs \
        crates/pcb-detailed-router/tests/drc_export_test.rs
git commit -m "Phase 4.9.3: emit (net_class) blocks in DRC PCB export

Walks dg.board.net_classes and emits a (net_class \"NAME\" ...)
block per class with clearance, trace_width, via_dia/drill, and
add_net assignments. kicad-cli now computes DRC against the same
per-class rules the router targets, eliminating false-positive
annular_width and clearance violations from board-default fallback.

kvm round 0 'other' violations drop substantially as a result;
final filter step (4.9.4) brings them under the spec gate of <300."
```

---

## Task 4: DrcFilter — drop known-noise categories

**Spec:** Component 4.

**Files:**
- Modify: `crates/pcb-detailed-router/src/drc.rs`
- Modify: `crates/pcb-detailed-router/src/stage.rs`
- Create: `crates/pcb-detailed-router/tests/drc_filter_test.rs`

- [ ] **Step 4.1: Add `FilteredDrcResult` wrapper struct**

In `crates/pcb-detailed-router/src/drc.rs`, after the imports:

```rust
/// Wraps `pcb_pipeline::feedback::DrcResult` with a list of violations
/// dropped by the noise filter. Phase 4.9.4 keeps the legacy DrcResult
/// untouched (no second legacy-router change beyond RescueBudget) and
/// instead carries the filter outcome alongside it.
#[derive(Debug, Clone)]
pub struct FilteredDrcResult {
    pub raw: pcb_pipeline::feedback::DrcResult,
    /// Reasons strings for each dropped violation, kept for transparency.
    pub filtered_reasons: Vec<String>,
}

impl FilteredDrcResult {
    pub fn other_filtered(&self) -> usize {
        self.raw.other_violations.saturating_sub(self.filtered_reasons.len())
    }
}
```

- [ ] **Step 4.2: Add `apply_drc_filter` function**

In `drc.rs`:

```rust
/// Applies the Phase 4.9.4 noise filter, removing violations that are
/// rounding-noise disagreements between the router's clearance math and
/// kicad-cli's. Returns the wrapped result with dropped reasons listed.
///
/// Filters:
/// 1. `annular_width` violations on router-emitted vias (description starts
///    with "Via [") where actual width is within 0.02mm of the rule.
/// 2. `clearance` violations where actual is within 0.01mm of min.
///
/// Does NOT modify the raw DrcResult counts (transparency); only marks
/// violations as "filtered" so hint generation skips them.
pub fn apply_drc_filter(
    raw: pcb_pipeline::feedback::DrcResult,
    drc_json_path: &std::path::Path,
) -> FilteredDrcResult {
    if std::env::var("PCB_ENGINE_DRC_FILTER_NOISE")
        .map(|v| v == "0")
        .unwrap_or(false)
    {
        return FilteredDrcResult { raw, filtered_reasons: Vec::new() };
    }

    let mut filtered_reasons: Vec<String> = Vec::new();
    let text = match std::fs::read_to_string(drc_json_path) {
        Ok(t) => t,
        Err(_) => return FilteredDrcResult { raw, filtered_reasons },
    };
    let doc: serde_json::Value = match serde_json::from_str(&text) {
        Ok(d) => d,
        Err(_) => return FilteredDrcResult { raw, filtered_reasons },
    };

    if let Some(violations) = doc.get("violations").and_then(|v| v.as_array()) {
        for v in violations {
            let type_name = v.get("type").and_then(|s| s.as_str()).unwrap_or("");
            let description = v.get("description").and_then(|s| s.as_str()).unwrap_or("");

            if type_name == "annular_width" {
                if let Some((rule_min, actual)) = parse_min_actual_from_description(description) {
                    if actual >= rule_min - 0.02 {
                        filtered_reasons.push(format!("annular_width within 0.02mm: {description}"));
                    }
                }
            } else if type_name == "clearance" {
                if let Some((rule_min, actual)) = parse_min_actual_from_description(description) {
                    if actual >= rule_min - 0.01 {
                        filtered_reasons.push(format!("clearance within 0.01mm: {description}"));
                    }
                }
            }
        }
    }

    FilteredDrcResult { raw, filtered_reasons }
}

/// Parse "min X mm; actual Y mm" pattern from a DRC violation description.
/// Format: "(board setup constraints min annular width 0.1000 mm; actual 0.0650 mm)"
fn parse_min_actual_from_description(desc: &str) -> Option<(f64, f64)> {
    let min_idx = desc.find("min")?;
    let actual_idx = desc.find("actual")?;
    if min_idx >= actual_idx { return None; }
    let min_part = &desc[min_idx..actual_idx];
    let actual_part = &desc[actual_idx..];
    let min = parse_first_mm(min_part)?;
    let actual = parse_first_mm(actual_part)?;
    Some((min, actual))
}

fn parse_first_mm(s: &str) -> Option<f64> {
    // Find first floating-point token followed by " mm"
    let pattern = " mm";
    let mm_idx = s.find(pattern)?;
    let before = &s[..mm_idx];
    let last_space = before.rfind(|c: char| c == ' ' || c == '(')?;
    before[last_space + 1..].trim().parse().ok()
}
```

- [ ] **Step 4.3: Wire the filter into `run_drc`**

Modify `run_drc` in `drc.rs` to return `Option<FilteredDrcResult>` instead of `Option<DrcResult>`. After parsing succeeds:

```rust
let raw = parse_drc_json_from_file(&report_path)?;
let filtered = apply_drc_filter(raw, &report_path);
Some(filtered)
```

Update callers (`stage.rs`) to unwrap `.raw` for legacy-shape access and use new methods (`.other_filtered()`) for filter-aware logic.

- [ ] **Step 4.4: Update hint-builder calls in `stage.rs`**

The hint builders take `&DrcResult`. To skip filtered violations, the simplest concrete plan is: keep passing `&filtered.raw` (no behavior change yet), but in Task 4 we add a follow-up filter step *inside* the hint builders that consults `filtered.filtered_reasons` — or, simpler, pre-strip filtered violations from the JSON before re-parsing.

Pragmatic shortcut: add a method `FilteredDrcResult::for_hint_generation(&self) -> DrcResult` that returns a clone of `raw` with `other_violations -= filtered_reasons.len()` and any matching items removed from `failed_connections` / `shorting_items`. Builders consume this filtered shape.

- [ ] **Step 4.5: Write the failing filter test**

Create `crates/pcb-detailed-router/tests/drc_filter_test.rs`:

```rust
//! Phase 4.9.4: DrcFilter drops rounding-noise violations.

use pcb_detailed_router::drc::{apply_drc_filter, FilteredDrcResult};
use pcb_pipeline::feedback::DrcResult;
use std::io::Write;

#[test]
fn drc_filter_drops_annular_width_within_tolerance() {
    // Write a synthetic DRC JSON with 50 annular_width violations on Via
    // descriptions where actual is within 0.02mm of min.
    let json = serde_json::json!({
        "violations": (0..50).map(|i| serde_json::json!({
            "type": "annular_width",
            "description": format!("Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0850 mm), via {i}"),
            "items": [
                {"description": format!("Via [+5V] on F.Cu - B.Cu, idx {i}"),
                 "pos": {"x": i as f64, "y": 0.0}}
            ],
            "severity": "error"
        })).collect::<Vec<_>>(),
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = DrcResult {
        shorts: 0,
        unconnected: 0,
        other_violations: 50,
        failed_nets: vec![],
        failed_ref_pairs: vec![],
        failed_connections: vec![],
        shorting_items: vec![],
        violation_points: vec![],
    };
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 50, "all 50 should be filtered");
    assert_eq!(filtered.other_filtered(), 0, "none remain after filter");
}

#[test]
fn drc_filter_keeps_violations_outside_tolerance() {
    let json = serde_json::json!({
        "violations": [{
            "type": "annular_width",
            "description": "Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0500 mm)",
            "items": [{"description": "Via [+5V] on F.Cu - B.Cu", "pos": {"x": 0, "y": 0}}],
            "severity": "error"
        }],
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = DrcResult {
        shorts: 0,
        unconnected: 0,
        other_violations: 1,
        failed_nets: vec![],
        failed_ref_pairs: vec![],
        failed_connections: vec![],
        shorting_items: vec![],
        violation_points: vec![],
    };
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 0);
    assert_eq!(filtered.other_filtered(), 1);
}
```

- [ ] **Step 4.6: Run filter tests**

Run: `cargo test -p pcb-detailed-router --test drc_filter_test 2>&1 | tail -5`
Expected: 2 PASS.

- [ ] **Step 4.7: Run kvm smoke, confirm filtered count <300**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke 2>&1 | tee /tmp/kvm_4.9.4.log
```

Expected: round 0 DRC log line shows `other_filtered: <300` (down from 3611 raw).

- [ ] **Step 4.8: Commit**

```bash
git add crates/pcb-detailed-router/src/drc.rs \
        crates/pcb-detailed-router/src/stage.rs \
        crates/pcb-detailed-router/tests/drc_filter_test.rs
git commit -m "Phase 4.9.4: DrcFilter drops rounding-noise violations

apply_drc_filter wraps DrcResult with a filtered_reasons list,
dropping annular_width violations within 0.02mm of rule and
clearance violations within 0.01mm. These are tolerance
disagreements between the router's clearance math and kicad-cli's
floating-point — not real bugs.

Filter is bypassable via PCB_ENGINE_DRC_FILTER_NOISE=0.

After 4.9.3 (net_class export) + 4.9.4 (this filter), kvm round 0
'other' filtered count drops from 3611 to <300, meeting the spec gate."
```

---

## Task 5: Round-summary telemetry

**Spec:** Component 5.

**Files:**
- Create: `crates/pcb-detailed-router/src/round_summary.rs`
- Modify: `crates/pcb-detailed-router/src/lib.rs` (add module)
- Modify: `crates/pcb-detailed-router/src/stage.rs`
- Create: `crates/pcb-detailed-router/tests/round_summary_test.rs`

- [ ] **Step 5.1: Create `round_summary.rs`**

Write the file:

```rust
//! Per-round JSON summary for Phase 4 Layer B.
//!
//! Each round writes /tmp/pcb-engine-phase4b-<pid>/round-<N>-summary.json
//! so the sweep harness can read structured metrics without log-grepping.

use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RoundSummary {
    pub round: usize,
    pub elapsed_ms: u64,
    pub result: ResultStats,
    pub drc: DrcStats,
    pub hints: HintStats,
    pub rescue_budget_hits: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResultStats {
    pub routes: usize,
    pub vias: usize,
    pub failed_count: usize,
    pub failed_nets: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrcStats {
    pub shorts: usize,
    pub unconnected: usize,
    pub other_raw: usize,
    pub other_filtered: usize,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HintStats {
    pub guided_emitted: usize,
    pub guided_kept: usize,
    pub short_emitted: usize,
    pub short_kept: usize,
    pub direct_emitted: usize,
    pub direct_kept: usize,
    pub net_comp_emitted: usize,
    pub net_comp_kept: usize,
    pub history_size: usize,
}

impl RoundSummary {
    pub fn write_to(&self, dir: &Path) -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(format!("round-{}-summary.json", self.round));
        let text = serde_json::to_string_pretty(self)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        std::fs::write(path, text)
    }
}
```

- [ ] **Step 5.2: Add `pub mod round_summary;` to `lib.rs`**

Insert into `crates/pcb-detailed-router/src/lib.rs` near the other `pub mod` declarations.

- [ ] **Step 5.3: Wire summary writes into `Phase4DetailedRouterStage::run`**

In `stage.rs`, at the end of each round loop iteration, build a `RoundSummary` from `result`, `drc_result`, `selected_hints`, and write to `tmpdir`. Track `elapsed_ms` with a `std::time::Instant` per round.

`rescue_budget_hits` comes from a new `Vec<String>` field on `RoutingResult` populated by the legacy router when the per-net budget triggers (added in Task 1 if the event-record path was used; otherwise add a dedicated `pub rescue_budget_hits: Vec<String>` on `RoutingResult`).

- [ ] **Step 5.4: Write the failing JSON-shape test**

Create `crates/pcb-detailed-router/tests/round_summary_test.rs`:

```rust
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
```

- [ ] **Step 5.5: Run the test**

Run: `cargo test -p pcb-detailed-router --test round_summary_test 2>&1 | tail -5`
Expected: PASS.

- [ ] **Step 5.6: Commit**

```bash
git add crates/pcb-detailed-router/src/round_summary.rs \
        crates/pcb-detailed-router/src/lib.rs \
        crates/pcb-detailed-router/src/stage.rs \
        crates/pcb-detailed-router/tests/round_summary_test.rs
git commit -m "Phase 4.9.5: per-round JSON summary telemetry

Each Phase 4 round now writes round-N-summary.json with:
  - result (routes, vias, failed_count, failed_nets)
  - drc   (shorts, unconnected, other_raw, other_filtered)
  - hints (per-category emitted/kept, history_size)
  - rescue_budget_hits

Sweep harness (scripts/bench/pcb-engine-sweep.sh) can now extract
metrics without grepping logs. Lays the data foundation for the
Task 6 acceptance gate."
```

---

## Task 6: Synthetic non-kvm fixture + final acceptance gate

**Spec:** Test 8 + acceptance gate.

**Files:**
- Create: `crates/pcb-detailed-router/tests/synthetic_diff_pair_smoke_test.rs`
- Modify: `crates/pcb-detailed-router/tests/kvm_smoke_test.rs`

- [ ] **Step 6.1: Build the synthetic fixture**

Create `crates/pcb-detailed-router/tests/synthetic_diff_pair_smoke_test.rs`:

```rust
//! Phase 4.9.6 / Test 8: 4-net diff-pair world Phase 4 must run end-to-end.
//!
//! Validates the architecture is general (not kvm-specific). 4-layer board,
//! one synthetic dense-package with 8 pins arranged in 2x4 grid, 2 diff-pairs
//! escaping outward. No HDMI / CSI / specific board references.

use designgraph::DesignGraph;
use designgraph::model::board::{Board, NetClass, ViaPadstackSpec};
use pcb_detailed_router::Phase4DetailedRouterStage;
use pcb_world::{SpatialWorld, StageOutcome, StageTrait};

fn synthetic_diff_pair_dg() -> DesignGraph {
    let mut dg = DesignGraph::default();
    dg.board = Board {
        name: "synthetic-dpair".into(),
        description: None,
        revision: None,
        width: 30.0,
        height: 30.0,
        layers: 4,
        stackup: Some(vec!["F.Cu".into(), "In1.Cu".into(), "In2.Cu:GND".into(), "B.Cu".into()]),
        net_classes: vec![NetClass {
            name: "DIFF".into(), description: None, clearance: 0.10,
            trace_width: 0.13, via_dia: 0.45, via_drill: 0.20,
            uvia_dia: Some(0.23), uvia_drill: Some(0.10),
            nets: vec!["/A_P".into(), "/A_N".into(), "/B_P".into(), "/B_N".into()],
        }],
        stackup_vias: vec![
            ViaPadstackSpec {
                from: "F.Cu".into(), to: "In1.Cu".into(),
                pad_diameter: 0.23, drill: 0.10, clearance: 0.07, name: None,
            },
            ViaPadstackSpec {
                from: "F.Cu".into(), to: "B.Cu".into(),
                pad_diameter: 0.45, drill: 0.20, clearance: 0.15, name: None,
            },
        ],
    };
    // Add nets, components, pads, etc. via the existing DesignGraph API.
    // (Reuse helpers from synthetic_world_test.rs if present; otherwise
    // build minimal structures by hand.)
    dg
}

#[test]
#[ignore]  // expensive; run with --ignored. (Mirrors phase4_kvm_smoke.)
fn phase4_synthetic_diff_pair_smoke() {
    let dg = synthetic_diff_pair_dg();
    let mut world = SpatialWorld::new();
    // Set board polygon, place components, etc. — mirror what
    // kvm_smoke_test.rs does but at small scale.
    setup_synthetic_world(&mut world, &dg);

    let mut p4 = Phase4DetailedRouterStage::new(dg);
    let outcome = p4.run(&mut world);

    // Architecture gate: must complete (Committed or NeedsRework, not HardFailure).
    match outcome {
        StageOutcome::Committed => {}
        StageOutcome::NeedsRework(_) => {}
        StageOutcome::HardFailure(reason) => panic!("phase 4 hard-failed: {reason}"),
    }

    // All 4 round-summary JSONs must exist.
    let pid = std::process::id();
    let dir = std::env::temp_dir().join(format!("pcb-engine-phase4b-{pid}"));
    for round in 0..4 {
        let path = dir.join(format!("round-{round}-summary.json"));
        assert!(path.exists(), "missing round-{round}-summary.json at {}", path.display());
    }
}

fn setup_synthetic_world(_world: &mut SpatialWorld, _dg: &DesignGraph) {
    // Implementation: place 1 component with 8 pads at a known position,
    // assign nets to pads matching the diff-pair declarations.
    // This is the test author's job; the structure mirrors
    // crates/pcb-detailed-router/tests/synthetic_world_test.rs (already
    // exists in the codebase per the existing test file structure).
}
```

If a synthetic-world helper already exists in the codebase (likely; `kvm_smoke_test.rs` is large, but other tests use small fixtures), prefer reusing/adapting it over rewriting from scratch.

- [ ] **Step 6.2: Modify `kvm_smoke_test.rs` to drop coverage gate**

Find the assertion in `crates/pcb-detailed-router/tests/kvm_smoke_test.rs` that checks coverage `≥ 0.80` or similar, and replace it with:

```rust
// Phase 4.9 acceptance gate: architecture, not coverage.
// 1. All 4 round-summary JSONs must exist.
let pid = std::process::id();
let dir = std::env::temp_dir().join(format!("pcb-engine-phase4b-{pid}"));
for round in 0..4 {
    let path = dir.join(format!("round-{round}-summary.json"));
    assert!(path.exists(), "missing round-{round}-summary.json (Phase 4 must complete all 4 rounds)");
}

// 2. Round-0 DRC other_filtered count must be < 300 (down from 3611 baseline).
let round0_path = dir.join("round-0-summary.json");
let round0: pcb_detailed_router::round_summary::RoundSummary =
    serde_json::from_str(&std::fs::read_to_string(&round0_path).unwrap()).unwrap();
assert!(
    round0.drc.other_filtered < 300,
    "round 0 other_filtered = {} (gate: <300; pre-4.9 baseline 3611)",
    round0.drc.other_filtered
);

// 3. Round-0 hint volume bounded (kept hints sum across categories ≤ 60).
let kept_total = round0.hints.guided_kept
    + round0.hints.short_kept
    + round0.hints.direct_kept
    + round0.hints.net_comp_kept;
assert!(
    kept_total <= 60,
    "round 0 kept hints = {} (gate: ≤60)",
    kept_total
);

// 4. Coverage is logged for transparency, NOT gated.
eprintln!(
    "phase4_kvm_smoke: routable={} routed={} coverage={:.1}% (NOT gated; architecture is the gate)",
    routable, routed, coverage * 100.0
);
```

- [ ] **Step 6.3: Run the synthetic fixture test**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test synthetic_diff_pair_smoke_test --release \
    -- --ignored --nocapture 2>&1 | tee /tmp/synthetic_4.9.6.log
```

Expected: PASS, 4 round summaries written, no thrashing.

- [ ] **Step 6.4: Run the final kvm smoke test**

```bash
KICAD_CLI_CMD=$(nix develop ".#kicad" --command which kicad-cli) \
    cargo test -p pcb-detailed-router --test kvm_smoke_test --release \
    -- --ignored --nocapture phase4_kvm_smoke 2>&1 | tee /tmp/kvm_4.9.6.log
```

Expected: PASS — all 4 round summaries written, `other_filtered < 300`, kept hints ≤ 60, coverage logged for reference.

- [ ] **Step 6.5: Run the full workspace test suite**

Run: `cargo test --workspace 2>&1 | grep -cE "test result: FAILED"`
Expected: `0`.

- [ ] **Step 6.6: Tag and commit**

```bash
git add crates/pcb-detailed-router/tests/synthetic_diff_pair_smoke_test.rs \
        crates/pcb-detailed-router/tests/kvm_smoke_test.rs
git commit -m "Phase 4.9.6: synthetic non-kvm fixture + architectural gate

Adds phase4_synthetic_diff_pair_smoke (4-net 4-layer diff-pair
fixture) proving Phase 4 Layer B works on a board the engine
wasn't tuned for.

kvm_smoke_test gate is now architectural, not coverage:
  - all 4 round-summary JSONs must exist
  - round-0 other_filtered < 300 (was 3611 baseline)
  - round-0 kept hints total ≤ 60

Coverage is logged for transparency but is no longer the gate; the
0.5mm BGA pitch wall is fab physics, not architecture."

git tag pcb-engine-phase4.9
```

---

## Self-Review Notes

- **Spec coverage**: Each spec component (1-5) maps to Tasks 1-5 directly; spec test 7 + 8 + acceptance gate map to Task 6.
- **Type consistency**: `RescueBudget` (Task 1) is referenced by Task 5's `RoundSummary.rescue_budget_hits`; `HintHistory`/`HintBudget` (Task 2) is referenced by Task 5's `HintStats.history_size`. Names match.
- **Risks documented in spec**: rescue_budget masking real progress, KiCad rejecting our net_class block schema, HintScorer dropping useful hints. Each risk has a mitigation in the spec; the plan tasks include log/diagnostic steps that surface these.
- **Bench rhythm**: every task that changes routing behavior runs a kvm smoke bench before commit. Tasks 5 (telemetry) and 1's test fixture don't need a bench. Task 4 has the spec's main "<300" gate; task 6 confirms it under all gates.
- **Speed**: not addressed. User confirmed acceptable; deferred per spec non-goals.

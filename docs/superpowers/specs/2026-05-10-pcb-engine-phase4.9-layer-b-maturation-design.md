# PCB Engine — Phase 4.9 (Layer B Maturation) Design

**Date**: 2026-05-10
**Author**: Josh + Claude
**Status**: Spec — implementation plan to follow

## Context

Phase 4.8 Layer B (kicad-cli DRC + cross-round hint feedback) was committed
in commits `9ee6cdf1`, `118e187d`, `012e431d`, `a33d81f1` over 2026-05-09.
The architecture is empirically working: kvm Phase 4 round 0 → round 1 went
from 25 failed nets / 243 DRC unconnected to 23 failed / 213 unconnected,
with 204 actionable hints flowing into round 1. **First time the new engine
demonstrated cross-round improvement on this board.**

But the loop is operationally broken in three ways:

1. **No termination guarantee.** Round 2 entered an infinite-style retry
   loop on `CSI_D1P` endpoint-escape: 36+ consecutive log lines of the
   same `added 4 legal offset via node(s)` operation against alternating
   endpoints, no progress toward commit, no upper bound on retries.

2. **Hints flood the router.** Round 0's DRC produced 204 hints for round
   1 (163 guided + 16 short + 9 direct + 16 net_comp). Round 1 produced
   189 for round 2. With ~25 actually-failed nets, ~8× as many hints as
   problems exist. The router thrashes trying to apply low-quality hints
   that conflict with successful routes.

3. **DRC noise drowns the signal.** Round 0's DRC reported 3611 "other"
   violations vs 199 shorts + 243 unconnected. Most "other" are
   `annular_width` and `clearance` violations where KiCad's default
   clearances differ from what the router's stackup catalog targets,
   because `dg.board.net_classes` are not exported into the world-PCB
   passed to kicad-cli. The router routed correctly per its own rules;
   KiCad disagrees because it doesn't see those rules.

The "we had 0/0/0 before this rearchitect" goal turns out to have been a
phantom (CLAUDE.md says the legacy baseline was 0/10, and
`feedback_diff_pair_n_padstack_wall.md` shows 0/3 was the real best,
constrained by 0.5 mm BGA pitch + 0.45 mm thru-via hole-to-hole). So
chasing kvm 0/0 as the gate is wrong-headed. The architecture is what
needs to be clean.

## Goals

1. **Termination guaranteed.** Every rescue loop has a hard cap. No round,
   no net, no escape attempt can spin forever. Round 2-4 must always
   reach a final summary line.
2. **Hints are signal, not noise.** Capped volume per builder,
   severity-weighted, deduplicated round-over-round. Target: ≤60 hints
   per round (sum across categories), with ≥80% of those passing the
   severity floor (KiCad error-level) and not present in `HintHistory`
   from a prior round.
3. **DRC report matches router intent.** Export `[[net_classes]]` from
   designgraph so KiCad uses the router's clearance/trace_width, not
   board defaults. Target: kvm round 0 "other" violations drop from 3611
   → <300.
4. **Architecture validated on >1 board.** No thrashing on any input.
   Hint volume bounded and quality-floored (see Acceptance Gate). The
   kvm coverage percentage is a *measurement*, not the gate.

## Non-goals

- **kvm 0/0.** The 0.45 mm thru-via at 0.5 mm BGA pitch wall is fab-tier
  physics. `feedback_diff_pair_n_padstack_wall.md` documents this; no
  algorithmic fix can violate hole-to-hole DRC.
- **Speed.** User confirmed "just don't get stuck" is fine; even a 4-hour
  bench is acceptable. Speed work deferred to a later phase if needed.
- **Replacing the legacy router.** The Phase 4 adapter wraps
  `pcb_router::route_design::route_design_v2`; that function stays the
  authoritative routing path. We add per-net rescue budgets to it but
  don't refactor.
- **Cross-stage feedback (Phase 4.7).** Already shipped. Phase 4.9
  improves the Phase 4 round loop only. Feedback to Phase 1/2/3 is
  unchanged.

## Components

### 1. RescueBudget — termination guarantee

New struct on `pcb_router::routing_types::RoutingConfig`:

```rust
#[derive(Debug, Clone)]
pub struct RescueBudget {
    /// Max retries per (net, endpoint) before the net is added to the
    /// failed set and rescue moves on. 0 disables the cap (legacy behavior).
    pub max_per_net: usize,
    /// Max total rescue iterations across all nets per round. 0 disables.
    pub max_total: usize,
}

impl Default for RescueBudget {
    fn default() -> Self {
        Self { max_per_net: 8, max_total: 200 }
    }
}
```

`pcb_router::rescue::*` paths (`endpoint_escape_loop`,
`recursive_shove_loop`, `pin_access_v3`) add a counter check before
each iteration. When `max_per_net` is reached for a net, that net is
added to the round's `failed` set and rescue continues on the next
unfailed net. When `max_total` is reached, the rescue phase exits and
the round commits whatever's been routed.

Telemetry: each budget hit emits a single log line:
`rescue: budget hit for <net> after <N> retries — adding to failed set`.
This makes "structurally hard" nets visible without grepping log volume.

This is the **only legacy router change** in Phase 4.9. Touches
`crates/router/src/rescue.rs` and `crates/router/src/route_all.rs`.
Estimated 50–80 LOC + tests.

### 2. HintBudget + HintScorer + HintHistory — hint volume + quality

New types in `crates/pcb-detailed-router/src/hint_builders.rs`:

```rust
#[derive(Debug, Clone)]
pub struct HintBudget {
    pub max_guided: usize,    // default 20
    pub max_short: usize,     // default 10
    pub max_direct: usize,    // default 15
    pub max_net_comp: usize,  // default 15
}

pub struct HintScorer<'a> {
    history: &'a HintHistory,
}

impl HintScorer<'_> {
    pub fn score<H: Hint>(&self, h: &H) -> f64 {
        // base = severity (KiCad error=2.0, warning=1.0)
        // density = 1 + 0.1 * (count of other hints within 1mm at same layer)
        // novelty = 1.0 if (net, position_quantized) not in history; else 0.3
        // total = base * density * novelty
    }
}

pub struct HintHistory {
    /// (net_name, x_quantized, y_quantized, layer) keys of hints applied
    /// in prior rounds.
    seen: std::collections::HashSet<(String, i32, i32, String)>,
}
```

The four `build_*_hints` functions are wrapped by a top-level
`build_all_hints(drc, pad_refs, stackup, history, budget) -> Hints`
that scores all candidates, sorts descending, and selects up to the
budget per category. Returns the kept hints + writes to `history`.

`Phase4DetailedRouterStage` owns one `HintHistory` across rounds; passes
it to the hint builders each round; builders update it.

Test fixtures cover: severity ordering, top-N selection, history
deduplication.

### 3. NetClassExporter — DRC matches router

Modify `crates/pcb-detailed-router/src/drc.rs::export_world_for_drc`
to emit:

```
(net_class "BGA_ESCAPE"
    "Fine-pitch BGA escape clearances"
    (clearance 0.05) (trace_width 0.10)
    (via_dia 0.23) (via_drill 0.10)
    (uvia_dia 0.23) (uvia_drill 0.10)
    (add_net "/HDMI_D0_P") ...)
(net_class "DIFF" ...)
```

`dg.board.net_classes` already has the data
(`crates/designgraph/src/model/board.rs::NetClass`). The `add_net`
list comes from the class's `nets` field. The exported PCB now uses
the same clearance KiCad will check against.

Test: synthetic 4-layer world with one BGA_ESCAPE class and a 0.06 mm
trace at 0.07 mm spacing. Without net_class export, KiCad flags it
(default clearance 0.20). With export, no violation. Asserts the diff.

### 4. DrcFilter — drop known-noise categories

After `parse_drc_json_from_file`, run `apply_drc_filter(report)` which
filters out:

- `annular_width` violations *only when* the violating item is a router
  emitted via (matchable by `description` containing `Via [`) AND the
  actual annular ring is within 0.02 mm of the rule. This catches
  rounding-noise disagreements between router clearance math and KiCad's.
- `clearance` violations where `actual` is within 0.01 mm of `min` (pure
  rounding).

Filtered violations are kept in the JSON report (transparency) but
excluded from hint generation.

`pcb_pipeline::feedback::DrcResult` is **not modified** — that's a
legacy crate and Phase 4.9 only touches the legacy router for
RescueBudget. Instead, `pcb-detailed-router` introduces a wrapper:

```rust
pub struct FilteredDrcResult {
    pub raw: DrcResult,                   // from pcb_pipeline::feedback
    pub filtered_violations: Vec<...>,    // dropped, with reasons
    pub filtered_other_count: usize,      // raw.other_violations - dropped.len()
}
```

`run_drc` returns `FilteredDrcResult`. Hint builders take the wrapper
and operate on the post-filter shape.

Configurable: `PCB_ENGINE_DRC_FILTER_NOISE=0` bypasses the filter for
debugging. Default behavior is to filter.

### 5. Round-summary telemetry

After each round in `Phase4DetailedRouterStage::run`, write
`/tmp/pcb-engine-phase4b-<pid>/round-<N>-summary.json` with:

```json
{
  "round": 0,
  "elapsed_ms": 3500000,
  "result": {
    "routes": 160,
    "vias": 163,
    "failed_count": 25,
    "failed_nets": ["...", "..."]
  },
  "drc": {
    "shorts": 199,
    "unconnected": 243,
    "other_raw": 3611,
    "other_filtered": 145
  },
  "hints": {
    "guided_emitted": 145, "guided_kept": 20,
    "short_emitted": 16, "short_kept": 10,
    "direct_emitted": 9, "direct_kept": 9,
    "net_comp_emitted": 16, "net_comp_kept": 15,
    "history_size": 54
  },
  "rescue_budget_hits": ["CSI_D1P", "HDMID0N"]
}
```

Sweep harness reads these instead of regex-grepping logs.
New module: `crates/pcb-detailed-router/src/round_summary.rs`.

## Tests

| # | Test | Location | Asserts |
|---|---|---|---|
| 1 | `rescue_budget_caps_per_net_loop` | `crates/router/tests/` | Synthetic 1-net unroutable world → net joins `failed` after exactly `max_per_net` retries; total iterations bounded. |
| 2 | `hint_scorer_severity_orders_hints` | `crates/pcb-detailed-router/tests/hint_builders_test.rs` | 100 synthetic violations of mixed severity → top-N picks errors before warnings. |
| 3 | `hint_history_dedups_repeats` | same file | 2 rounds with identical violations → round 2's emitted hints ⊆ history; ≥80% dropped. |
| 4 | `drc_export_writes_net_class_blocks` | `crates/pcb-detailed-router/tests/drc_export_test.rs` | 4-layer world with one BGA_ESCAPE class (clearance 0.05mm) and a 0.06mm trace at 0.07mm spacing → exported PCB contains the `(net_class)` block; kicad-cli reports 0 clearance violations on this trace pair (without the class, default 0.20mm clearance would flag it). |
| 5 | `drc_filter_drops_annular_noise` | `crates/pcb-detailed-router/tests/drc_filter_test.rs` | Synthetic DRC report with 50 annular_width on router vias within 0.02 mm of rule → filter drops 50, hint generation gets 0. |
| 6 | `round_summary_json_shape` | `crates/pcb-detailed-router/tests/round_summary_test.rs` | Full Phase 4 run → summary JSON exists per round, parses, has expected keys. |
| 7 | `phase4_kvm_smoke_completes_all_4_rounds` | `crates/pcb-detailed-router/tests/kvm_smoke_test.rs` (modified) | kvm Phase 4 finishes; all 4 rounds have summaries; final routes/vias/failed reported (no coverage gate). |
| 8 | `phase4_synthetic_diff_pair_smoke` | `crates/pcb-detailed-router/tests/synthetic_diff_pair_smoke_test.rs` (new) | Non-kvm 4-net diff-pair world Phase 4 runs end-to-end; architecture works on a board the engine wasn't tuned for. |

## Acceptance gate (architectural)

- All 8 tests above pass.
- `kvm Phase 4 smoke completes` — no thrashing, all 4 round-summary JSONs written.
- **DRC "other" filtered count on kvm round 0**: < 300 (down from 3611).
- **Hint volume bounded**: kept hints per round ≤ 60 across all
  categories, with the per-category breakdown matching `HintBudget`
  defaults (20 / 10 / 15 / 15).
- **Hint quality**: ≥ 80% of kept hints have severity == error and
  are not in `HintHistory` from a prior round.
- **Round-over-round hint dedup**: round N+1's kept hints overlap
  with round N's by < 30% (measured by `(net, position_quantized,
  layer)` keys).
- **Synthetic non-kvm fixture (test 8)** runs end-to-end without thrashing.
- **kvm coverage %** is reported for transparency but is *not* a gate. The 0.45 mm BGA pitch wall stands until placement/HDI changes.

## Implementation order

Each step is its own commit, with its own kvm bench (or unit-test-only
where bench would be wasted CPU). Each step compiles + tests green
before moving on.

| Step | Description | Bench? |
|---|---|---|
| 4.9.1 | RescueBudget + test 1 in `crates/router/`. | Yes — kvm Phase 4 must complete all 4 rounds (showcasing termination). |
| 4.9.2 | HintBudget + HintScorer + HintHistory + tests 2, 3. | Yes — kvm Phase 4 should show ≤ 60 hints/round and round-over-round dedup. |
| 4.9.3 | NetClassExporter + test 4. | Yes — kvm round 0 "other_raw" should drop substantially before filtering. |
| 4.9.4 | DrcFilter + test 5. | Yes — kvm round 0 "other_filtered" < 300. |
| 4.9.5 | Round-summary telemetry + test 6. | No — pure observability; verified by test 6. |
| 4.9.6 | Synthetic non-kvm fixture + test 8 + final kvm gate run. | Yes — full architecture acceptance bench. |

After 4.9.6, tag `pcb-engine-phase4.9` if the gate passes.

## Risks

- **Legacy router rescue paths are subtle.** The rescue/recursive_shove/
  pin_access_v3 implementations have implicit termination via internal
  state changes; adding an explicit budget could mask a bug where the
  router was actually progressing slowly. Mitigation: log every budget
  hit; spot-check a few in early bench output to confirm nets being
  budget-killed are genuinely stuck (same N candidates × M iterations).
- **net_class export ⊆ KiCad's full schema.** KiCad 10.0.1 may want
  additional fields (delay-tuning, gap, etc.) we don't supply.
  Mitigation: emit minimal fields; bench-test that DRC actually accepts
  the file. Fall back to per-net annotations if class blocks are
  rejected.
- **HintScorer false negatives.** Severity weighting + novelty filter
  might drop a hint that would have been useful. Mitigation: keep the
  unfiltered hint set in round-summary JSON; when a round shows worse
  results than the prior, we can audit which hints were dropped.

## Out of scope (deferred)

- Speed work (kvm wall time still ~3-4h after Phase 4.9; not a goal).
- Multi-round parallelism beyond round 0 (the round-N+1 hints depend on
  round N's DRC; sequential by design).
- Phase 5+ shrink improvements (separate spec).
- Replacing the legacy router (Phase 6 cleanup spec covers this).

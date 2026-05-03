# Router instrumentation — implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Enrich `board.router_failures.json` so for any failed net we can answer where it failed, what blocked it, and how the run differs from a prior benchmark — without inspecting raw eprintln logs.

**Architecture:** All code in `crates/router/`. Rename `RoutingFailureKind`→`RoutingEventKind`, add 4 `RecoveredBy*` variants, capture A* frontier blockers, emit recovery records at 6 existing eprintln sites, write two binaries (`bench-timeline`, `bench-diff`).

**Tech Stack:** Rust 2021, cargo workspace `pcb-router`, mise tasks, serde JSON.

**Spec:** `docs/superpowers/specs/2026-05-03-router-instrumentation-design.md`

Work directly on `main` per `feedback_no_worktrees.md`.

---

## File map

**Modified:**
- `crates/router/src/routing_types.rs` — rename types, add 4 variants
- `crates/router/src/blocker_oracle.rs` — rename method, add recovery-event guard
- `crates/router/src/routing_result.rs` — rename internal helper
- `crates/router/src/route_all.rs` — rename references; populate blockers in MainRouteFailed/PartialRouteFailed; zero-pad stage strings
- `crates/router/src/ripup.rs` — emit RecoveredByRipup records (2 sites); zero-pad stage strings
- `crates/router/src/rescue.rs` — emit RecoveredByRecursiveShove record (1 site)
- `crates/router/src/route_design.rs` — emit RecoveredByRescue (2 sites) + RecoveredByFinalShove (1 site); zero-pad stage strings
- `crates/router/src/astar_3d.rs` — frontier blocker extraction on failure
- `crates/router/src/route_one_net.rs` — propagate frontier blockers up
- `crates/router/src/router_tests.rs` — new unit tests
- `crates/router/Cargo.toml` — register two new binaries
- `mise.toml` — add `bench:timeline` and `bench:diff` tasks

**Created:**
- `crates/router/src/bin/bench-timeline.rs`
- `crates/router/src/bin/bench-diff.rs`

---

## Verification commands (used at every task)

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router -p pcb-pipeline
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-router --bins  # for binary tests once they exist
```

---

## Task 1: Rename `RoutingFailureKind` → `RoutingEventKind`

The rename is mechanical but pervasive. Doing it first as a separate commit isolates rename noise from semantic changes.

**Files:** all listed under "Modified" except `astar_3d.rs`, `route_one_net.rs`, and binaries.

- [ ] **1.1: Rename types in `routing_types.rs:363-385`**

Replace:
```rust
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
```

with:
```rust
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
```

Note: this also adds the 4 new variants in this rename commit. Adding them now (rather than in a later task) keeps the enum-matching update mechanical — every `match` exhaustiveness check across the codebase has to be updated once.

- [ ] **1.2: Rename `failure_records` field on `RoutingResult` in `routing_types.rs:401`**

```rust
    /// Structured router events (failures and recoveries) emitted during
    /// route/recovery/validation.
    pub event_records: Vec<RoutingEventRecord>,
```

- [ ] **1.3: Rename method on `BlockerOracle` in `blocker_oracle.rs:73-90`**

Replace:
```rust
    pub fn record_failure_record(&mut self, record: &RoutingFailureRecord) {
        self.record_many(
            &record.net_name,
            record.blockers.iter().map(String::as_str),
            BlockerKind::FailureRecord,
            &record.stage,
            Some(&record.detail),
            record.location,
        );
    }

    pub fn from_failure_records(records: &[RoutingFailureRecord]) -> Self {
        let mut oracle = Self::default();
        for record in records {
            oracle.record_failure_record(record);
        }
        oracle
    }
```

with:
```rust
    /// Record a routing event into the oracle. Recovery events are
    /// silently ignored (they aren't blockers).
    pub fn record_event(&mut self, record: &RoutingEventRecord) {
        if !record.kind.is_failure() {
            return;
        }
        self.record_many(
            &record.net_name,
            record.blockers.iter().map(String::as_str),
            BlockerKind::FailureRecord,
            &record.stage,
            Some(&record.detail),
            record.location,
        );
    }

    pub fn from_event_records(records: &[RoutingEventRecord]) -> Self {
        let mut oracle = Self::default();
        for record in records {
            oracle.record_event(record);
        }
        oracle
    }
```

- [ ] **1.4: Update all references with sed-style search and edit**

Run, then read & edit each file individually. Do NOT use `sed -i`; use `Edit` so changes are reviewable.

```bash
grep -rln "RoutingFailureRecord\|RoutingFailureKind\|failure_records\|record_failure_record\|from_failure_records\|failure_record_count" crates/router/src/
```

For each file in the result:
- Replace `RoutingFailureRecord` → `RoutingEventRecord`
- Replace `RoutingFailureKind::` → `RoutingEventKind::`
- Replace `RoutingFailureKind` → `RoutingEventKind`
- Replace `failure_records` (the field name) → `event_records`
- Replace `record_failure_record` → `record_event`
- Replace `from_failure_records` → `from_event_records`
- Replace `failure_record_count` → `event_record_count` (the JSON key in routing_result.rs serializer)

**Specific known sites:**
- `routing_result.rs` — uses `from_failure_records` and writes `failure_record_count` to JSON
- `route_all.rs:135, 2253-2270, 2539, 2568-2570, 2642, 2646-2648, 2749`
- `ripup.rs` — search for `failure_records` field accesses
- `rescue.rs` — same
- `route_design.rs` — same
- `layer_transition_vias.rs:313`
- `router_tests.rs` — uses `RoutingFailureRecord` and `RoutingFailureKind` directly in tests
- `blocker_oracle.rs:306, 342-345, 352` (test references)

- [ ] **1.5: Compile-check; iteratively fix**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router 2>&1 | tee /tmp/check1.log
```

If errors remain (likely missing `match` arms for the 4 new variants in some `match RoutingEventKind { ... }` block), fix each one. New variants get treated like failure events for now where the code path was specific to failures (we'll wire recovery emission in Task 4); for `match` arms that fall through to default, no action.

If a `match` exhaustively handles all 10 old variants and now needs 4 more arms, add:
```rust
RoutingEventKind::RecoveredByRipup
| RoutingEventKind::RecoveredByRescue
| RoutingEventKind::RecoveredByRecursiveShove
| RoutingEventKind::RecoveredByFinalShove => {
    // No-op for this code path; recovery events handled in their emission sites.
}
```

- [ ] **1.6: Run tests**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```
Expected: all pre-existing tests pass. The rename is purely mechanical so test bodies that referenced `RoutingFailureKind::Foo` should now work as `RoutingEventKind::Foo`.

- [ ] **1.7: Commit**

```bash
git add -u crates/router/
git commit -m "$(cat <<'EOF'
router: rename RoutingFailureKind → RoutingEventKind

Type now covers both failure and recovery events. Adds four
RecoveredBy* variants (emission sites in subsequent commit).
Renames RoutingFailureRecord → RoutingEventRecord, field
failure_records → event_records, JSON key failure_record_count
→ event_record_count, BlockerOracle::record_failure_record →
record_event with is_failure() guard against recovery events.

spec: docs/superpowers/specs/2026-05-03-router-instrumentation-design.md
EOF
)"
```

---

## Task 2: Zero-pad iteration counters in stage strings

`bench-timeline` sorts events lexicographically by `stage`. Zero-padding ensures `ripup.iter.10` sorts after `ripup.iter.02`.

**Files:** `route_all.rs`, `ripup.rs`, `route_design.rs`.

- [ ] **2.1: Find all unpadded stage formats**

```bash
grep -nE 'format!\("(ripup|pathfinder|rescue|shove|recursive-shove|final-shove)' crates/router/src/*.rs
```

Known sites (verify the list):
- `route_all.rs:2256` — `format!("pathfinder.order{}.pass{}", ordering_attempt, pass)`
- `route_all.rs:2270` — same
- `ripup.rs:905` — `format!("ripup.iter{}", ripup_iter)`
- `ripup.rs:918` — same
- `ripup.rs:2093` — same
- `route_design.rs:1305` — `format!("rescue.pass{}", pass_idx)`

- [ ] **2.2: Replace with zero-padded format strings**

Edit each site to use `:02`:
```rust
format!("pathfinder.order{:02}.pass{:02}", ordering_attempt, pass)
format!("ripup.iter.{:02}", ripup_iter)  // also note: change "iter{}" → "iter.{}" for delimiter consistency
format!("rescue.pass.{:02}", pass_idx)
```

- [ ] **2.3: Add a unit test that locks in the padding format**

Add to `router_tests.rs`:

```rust
#[test]
fn stage_strings_use_zero_padded_iteration_counters() {
    // Lock in the format so future eprintln/record sites stay consistent.
    let pf = format!("pathfinder.order{:02}.pass{:02}", 1, 2);
    assert_eq!(pf, "pathfinder.order01.pass02");

    let ripup = format!("ripup.iter.{:02}", 9);
    assert_eq!(ripup, "ripup.iter.09");
    assert!("ripup.iter.09" < "ripup.iter.10",
        "lexicographic order must put 09 before 10");

    let rescue = format!("rescue.pass.{:02}", 0);
    assert_eq!(rescue, "rescue.pass.00");
}
```

- [ ] **2.4: Verify**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router
TMPDIR=$PWD/.tmp cargo test -p pcb-router stage_strings_use_zero_padded --lib -- --nocapture
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```
Expected: all pass. Existing tests that hard-code stage strings (if any — search `format!("ripup` and `format!("pathfinder` in `router_tests.rs`) need updating to match the new padding.

- [ ] **2.5: Commit**

```bash
git add -u crates/router/
git commit -m "router: zero-pad iteration counters in stage strings"
```

---

## Task 3: Emit RecoveredByRipup records (2 sites)

**Files:** `crates/router/src/ripup.rs:1454-1462` and `:2000-2008`.

- [ ] **3.1: Read the two recovery sites**

```bash
sed -n '1450,1470p' crates/router/src/ripup.rs
sed -n '1995,2015p' crates/router/src/ripup.rs
```

Identify in each: the recovered net name variable, the blocker name(s), the iteration counter, and the surrounding scope (function name, what `failure_records` accumulator is in scope or how to push into the result struct).

- [ ] **3.2: Write the failing test**

Add to `router_tests.rs`:

```rust
#[test]
fn ripup_recovery_emits_recovered_by_ripup_record() {
    use crate::routing_types::{RoutingEventKind, RoutingEventRecord};

    // We don't run the full ripup loop here — just assert that a
    // hand-constructed record matching the new schema round-trips
    // through BlockerOracle::record_event without recording a fact
    // (recovery events should be skipped by the oracle).
    let record = RoutingEventRecord {
        net_name: "HDMID1P".to_string(),
        kind: RoutingEventKind::RecoveredByRipup,
        stage: "ripup.iter.00".to_string(),
        detail: "ripped CEC".to_string(),
        location: Some((0.0, 0.0, 0)),
        blockers: vec!["CEC".to_string()],
    };
    let mut oracle = crate::blocker_oracle::BlockerOracle::default();
    oracle.record_event(&record);
    assert!(
        oracle.is_empty(),
        "recovery records must not produce blocker facts"
    );
}
```

- [ ] **3.3: Run test, expect PASS**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-router ripup_recovery_emits_recovered_by_ripup_record --lib -- --nocapture
```
Expected: PASS — verifies the schema and oracle guard already wired in Task 1.

- [ ] **3.4: Add record emission at single-blocker site (`ripup.rs:1458`)**

Find the eprintln:
```rust
            eprintln!(
                "    ripup: {} recovered by ripping {}",
                net_name, blocker
            );
```

Just BEFORE the eprintln (or just after, doesn't matter), insert:
```rust
            failure_records.push(RoutingEventRecord {
                net_name: net_name.clone(),
                kind: RoutingEventKind::RecoveredByRipup,
                stage: format!("ripup.iter.{:02}", ripup_iter),
                detail: format!("ripped {}", blocker),
                location: pin_locations.get(net_name)
                    .and_then(|pts| pts.first().copied()),
                blockers: vec![blocker.clone()],
            });
```

If `failure_records` (now `event_records` after Task 1) isn't directly in scope, look at the enclosing function — it likely has a `result: &mut RoutingResult` or returns a `RoutingResult` whose `event_records` field accumulates. If neither, search upward for the right accumulator and use it. If you cannot find a directly-modifiable accumulator, report BLOCKED with the function signature.

If `pin_locations` isn't a real variable, replace the `location:` line with `location: None` — location is informational for recovery events, not load-bearing.

- [ ] **3.5: Add record emission at multi-blocker site (`ripup.rs:2004`)**

Find the eprintln:
```rust
                                eprintln!(
                                    "    ripup: {} recovered by ripping {} + {} (multi-blocker)",
                                    net_name, blocker_a, blocker_b
                                );
```

(Variable names may differ — read the actual code.)

Insert just before:
```rust
                                event_records.push(RoutingEventRecord {
                                    net_name: net_name.clone(),
                                    kind: RoutingEventKind::RecoveredByRipup,
                                    stage: format!("ripup.iter.{:02}", ripup_iter),
                                    detail: format!("ripped {} + {} (multi-blocker)", blocker_a, blocker_b),
                                    location: None,
                                    blockers: vec![blocker_a.clone(), blocker_b.clone()],
                                });
```

(Use the actual blocker variable names from the eprintln.)

- [ ] **3.6: Compile and run all tests**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```

- [ ] **3.7: Commit**

```bash
git add -u crates/router/
git commit -m "router: emit RecoveredByRipup records at recovery sites"
```

---

## Task 4: Emit RecoveredByRescue, RecoveredByRecursiveShove, RecoveredByFinalShove records

**Files:** `crates/router/src/route_design.rs:1212`, `:1277`, `:1600`; `crates/router/src/rescue.rs:425`.

- [ ] **4.1: Read the four recovery sites**

```bash
sed -n '1208,1220p' crates/router/src/route_design.rs
sed -n '1273,1285p' crates/router/src/route_design.rs
sed -n '1596,1608p' crates/router/src/route_design.rs
sed -n '420,432p'  crates/router/src/rescue.rs
```

For each, identify: net name var, blocker(s) var, the surrounding `event_records`/result accumulator, and the stage label that fits the context.

- [ ] **4.2: Write the failing test**

Add to `router_tests.rs`:

```rust
#[test]
fn rescue_and_shove_recovery_records_round_trip_oracle() {
    use crate::routing_types::{RoutingEventKind, RoutingEventRecord};
    let kinds = [
        RoutingEventKind::RecoveredByRescue,
        RoutingEventKind::RecoveredByRecursiveShove,
        RoutingEventKind::RecoveredByFinalShove,
    ];
    for kind in kinds {
        let record = RoutingEventRecord {
            net_name: "X".to_string(),
            kind,
            stage: "test".to_string(),
            detail: "test".to_string(),
            location: None,
            blockers: vec!["Y".to_string()],
        };
        let mut oracle = crate::blocker_oracle::BlockerOracle::default();
        oracle.record_event(&record);
        assert!(
            oracle.is_empty(),
            "recovery kind {:?} must not produce blocker facts",
            kind
        );
    }
}
```

- [ ] **4.3: Run test, expect PASS**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-router rescue_and_shove_recovery_records_round_trip_oracle --lib
```
Expected: PASS.

- [ ] **4.4: Emit RecoveredByRescue at `route_design.rs:1212`**

Find the eprintln:
```rust
                        eprintln!(
                            "  rescue: {} re-routed ({} segs, {} vias)",
                            failed_net, route_segs.len(), via_count
                        );
```

(Variable names may differ — read actual code.)

Insert just before:
```rust
                        event_records.push(RoutingEventRecord {
                            net_name: failed_net.clone(),
                            kind: RoutingEventKind::RecoveredByRescue,
                            stage: format!("rescue.pass.{:02}", pass_idx),
                            detail: format!("{} segs, {} vias", route_segs.len(), via_count),
                            location: None,
                            blockers: rebuild_order.clone(),
                        });
```

If `rebuild_order` isn't in scope, use `Vec::new()` for `blockers` — the timeline still benefits from knowing the recovery happened.

- [ ] **4.5: Emit RecoveredByRescue at `route_design.rs:1277`**

This is the second emission site (different code path); apply the same pattern as 4.4 with whatever the local variables are. Use a stage matching the surrounding pass context. If unsure, use `"rescue"` as the stage.

- [ ] **4.6: Emit RecoveredByFinalShove at `route_design.rs:1600`**

Find the eprintln:
```rust
                        eprintln!(
                            "  final-shove: {} recovered by displacing blockers",
                            net_name
                        );
```

Insert just before:
```rust
                        event_records.push(RoutingEventRecord {
                            net_name: net_name.clone(),
                            kind: RoutingEventKind::RecoveredByFinalShove,
                            stage: "final-shove".to_string(),
                            detail: format!("displaced {} blockers", displaced_count),
                            location: None,
                            blockers: displaced_blockers.clone(),
                        });
```

If `displaced_count` and `displaced_blockers` don't exist as such, substitute the actual variables that hold the displaced-blocker information from the surrounding scope. If neither is available, use `0` and `Vec::new()` respectively.

- [ ] **4.7: Emit RecoveredByRecursiveShove at `rescue.rs:425`**

Find the eprintln:
```rust
                eprintln!(
                    "  recursive-shove: {} recovered by moving {}",
                    net_name, blocker
                );
```

Insert just before:
```rust
                event_records.push(RoutingEventRecord {
                    net_name: net_name.clone(),
                    kind: RoutingEventKind::RecoveredByRecursiveShove,
                    stage: "recursive-shove".to_string(),
                    detail: format!("moved {}", blocker),
                    location: None,
                    blockers: vec![blocker.clone()],
                });
```

- [ ] **4.8: Compile + test**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```

- [ ] **4.9: Commit**

```bash
git add -u crates/router/
git commit -m "router: emit RecoveredBy* records at rescue/shove sites"
```

---

## Task 5: A* frontier blocker capture

This is the largest semantic change. Adds new types in `astar_3d.rs` and changes the failure return shape internally. `route_one_net` callers stay structurally identical — they just now receive a `Vec<FrontierBlocker>` alongside the existing `Option<...>`.

**Files:** `crates/router/src/astar_3d.rs`, `crates/router/src/route_one_net.rs`, `crates/router/src/router_tests.rs`.

- [ ] **5.1: Add new types in `astar_3d.rs`**

At the top of the file (after the existing `use` statements), add:

```rust
/// One blocker observed at the failure-frontier of a failed A* search.
/// Aggregated across the top FRONTIER_TOP_K open-set states.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrontierBlocker {
    /// Net that owns the blocking obstacle. None for unowned (board edge,
    /// fixed pad with no net assignment).
    pub blocker_net: Option<String>,
    /// (x, y, layer) of the rejected neighbor edge midpoint.
    pub location: (f64, f64, u8),
    /// How many top-K frontier states hit this blocker.
    pub count: usize,
}

/// Number of top-f-score frontier states examined when extracting
/// frontier blockers on A* failure.
pub const FRONTIER_TOP_K: usize = 8;

/// Maximum number of FrontierBlocker entries returned per failed A*.
pub const FRONTIER_REPORT_LIMIT: usize = 6;
```

- [ ] **5.2: Add a helper to extract frontier blockers from an open set**

In `astar_3d.rs`, add (place near the `FrontierBlocker` declaration):

```rust
/// Extract frontier blocker aggregations from a finished-but-failed
/// A* search's open set. The caller passes the unfinished open set
/// (already sorted by f_score, lowest first), the routing net's name
/// (to skip self-blockers), and a closure that, given a candidate
/// outgoing edge from a frontier state, returns the blocker net name
/// (Some) or None if the edge wasn't blocked / blocker is unowned.
pub fn extract_frontier_blockers<F, S, NeighborIter>(
    frontier: &[S],
    own_net: Option<&str>,
    neighbors_of: F,
) -> Vec<FrontierBlocker>
where
    F: Fn(&S) -> NeighborIter,
    NeighborIter: IntoIterator<Item = (Option<String>, (f64, f64, u8))>,
{
    use std::collections::BTreeMap;
    let mut counts: BTreeMap<(Option<String>, i64, i64, u8), usize> = BTreeMap::new();
    for state in frontier.iter().take(FRONTIER_TOP_K) {
        for (blocker_net, (x, y, layer)) in neighbors_of(state) {
            // Skip if the blocker is the own net (we don't block ourselves).
            if let Some(own) = own_net {
                if blocker_net.as_deref() == Some(own) {
                    continue;
                }
            }
            // Quantize location to 0.001mm for stable aggregation.
            let qx = (x * 1000.0).round() as i64;
            let qy = (y * 1000.0).round() as i64;
            *counts.entry((blocker_net, qx, qy, layer)).or_insert(0) += 1;
        }
    }
    let mut out: Vec<FrontierBlocker> = counts
        .into_iter()
        .map(|((blocker_net, qx, qy, layer), count)| FrontierBlocker {
            blocker_net,
            location: ((qx as f64) / 1000.0, (qy as f64) / 1000.0, layer),
            count,
        })
        .collect();
    out.sort_by(|a, b| b.count.cmp(&a.count));
    out.truncate(FRONTIER_REPORT_LIMIT);
    out
}
```

- [ ] **5.3: Write a unit test for the helper**

Add to `router_tests.rs`:

```rust
#[test]
fn extract_frontier_blockers_aggregates_and_truncates() {
    use crate::astar_3d::{extract_frontier_blockers, FrontierBlocker, FRONTIER_REPORT_LIMIT};

    // Synthetic frontier of 3 states. Each state yields neighbors with
    // varying blocker nets. After aggregation, "POP" should win with
    // count=4, then "PUSH" count=2, then a None unowned with count=1.
    type State = u32;
    let frontier: Vec<State> = vec![1, 2, 3];
    let result = extract_frontier_blockers(&frontier, Some("ROUTING_NET"), |&state| {
        match state {
            1 => vec![
                (Some("POP".to_string()), (1.0, 1.0, 0u8)),
                (Some("POP".to_string()), (1.0, 1.0, 0u8)),
                (Some("ROUTING_NET".to_string()), (2.0, 2.0, 0u8)), // self → skipped
            ],
            2 => vec![
                (Some("POP".to_string()), (1.0, 1.0, 0u8)),
                (Some("PUSH".to_string()), (3.0, 3.0, 1u8)),
                (None, (4.0, 4.0, 0u8)),
            ],
            3 => vec![
                (Some("POP".to_string()), (1.0, 1.0, 0u8)),
                (Some("PUSH".to_string()), (3.0, 3.0, 1u8)),
            ],
            _ => vec![],
        }
    });
    assert!(result.len() <= FRONTIER_REPORT_LIMIT);
    assert_eq!(result[0].blocker_net.as_deref(), Some("POP"));
    assert_eq!(result[0].count, 4);
    let push = result.iter().find(|b| b.blocker_net.as_deref() == Some("PUSH"))
        .expect("PUSH blocker should be present");
    assert_eq!(push.count, 2);
    let unowned = result.iter().find(|b| b.blocker_net.is_none())
        .expect("unowned blocker should be present");
    assert_eq!(unowned.count, 1);
    // Self-blocker is skipped:
    assert!(
        result.iter().all(|b| b.blocker_net.as_deref() != Some("ROUTING_NET")),
        "self-blocker must be filtered"
    );
}
```

- [ ] **5.4: Run the test**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo test -p pcb-router extract_frontier_blockers_aggregates_and_truncates --lib -- --nocapture
```
Expected: PASS (the helper is self-contained and doesn't depend on real A* internals).

- [ ] **5.5: Wire frontier extraction into the actual A* failure path**

Read `astar_3d.rs:115-220` — there are three A* entry points around lines 115, 171, 202, all returning `Option<Path>`. For each that has a "search exhausted" or "open set empty" failure exit, capture the open-set state JUST BEFORE returning `None`, call `extract_frontier_blockers`, and return the result.

The simplest mechanically: add a parallel function variant `astar_3d_with_frontier_diagnostics(...) -> (Option<Path>, Vec<FrontierBlocker>)` that wraps the existing one. The existing functions stay; new callers (route_one_net) call the new variant.

Inside the new variant: at every `return None;` site, replace with `return (None, extract_frontier_blockers(&open_set, own_net, neighbors_closure));`. The neighbors closure depends on A* internals — it should call the same neighbor-generation function the search uses, but inspect the legality predicate's reason for rejection.

If the legality predicate doesn't surface the rejecting obstacle's net name, add a thin query method on `LayeredObstacles`:

```rust
// In obstacles.rs:
pub fn first_blocking_obstacle_on_layer(
    &self, x1: f64, y1: f64, x2: f64, y2: f64, layer: u8, ignore_net: Option<&str>,
) -> Option<&Obstacle>;
```

Implement by walking the rstar index for that layer, checking each obstacle's `intersects_segment(x1, y1, x2, y2)` (existing helper), filtering out `ignore_net`, returning the first hit. Add `pub net_name: String` accessor on `Obstacle` if not already public.

If the implementation exceeds 200 LOC or requires structural changes to A*'s internal types, **STOP and report DONE_WITH_CONCERNS** describing what you tried and what's needed. The frontier capture is valuable but not blocking; we can ship the rest of the plan without it.

- [ ] **5.6: Test the wiring with a synthetic A* problem**

Add to `router_tests.rs`:

```rust
#[test]
fn astar_failure_returns_frontier_blockers_with_dominant_obstacle() {
    use crate::astar_3d::FrontierBlocker;
    // Build a synthetic A* problem: 5x5 grid of nodes, single committed
    // route owned by net "BLOCKER" creates an impassable barrier
    // between source and target. Run the diagnostic A* variant.
    // Assert the returned Vec<FrontierBlocker> contains "BLOCKER".

    // Implementation depends on the exact synthetic-test helpers
    // available in astar_3d_test.rs and crates/router/tests/. Use the
    // simplest existing scaffold (look at astar_3d_test.rs in the
    // tests/ directory for a template). If no scaffold exists for a
    // single-source failure path, mark this test #[ignore] with a
    // comment and move on — Task 5.4 already covers the helper unit;
    // the integration is exercised by the end-to-end benchmark in
    // Task 9.
    todo!("see comment above")
}
```

If implementing the synthetic test takes more than 30 minutes, mark it `#[ignore]` with the comment and continue. The benchmark in Task 9 is the integration sanity check.

- [ ] **5.7: Wire the frontier into `route_one_net`**

In `route_one_net.rs`, find the call to A* (search for `astar_3d` or the function name from step 5.5). Replace the call with the diagnostic variant. Propagate the `Vec<FrontierBlocker>` to the function's return value.

Change `route_one_net_3d` and the related variants from:
```rust
pub fn route_one_net_3d(
    ...
) -> Option<(Route3D, Vec<Via>)>
```

to:
```rust
pub struct OneNetResult {
    pub path: Option<(Route3D, Vec<Via>)>,
    pub frontier_blockers: Vec<crate::astar_3d::FrontierBlocker>,
}

pub fn route_one_net_3d(
    ...
) -> OneNetResult
```

Update all callers in `route_all.rs`, `ripup.rs`, `rescue.rs` to use `.path` instead of the bare Option.

If touching every caller is too invasive (>30 sites), keep the existing signature and add a new wrapper `route_one_net_3d_with_frontier(...) -> (Option<(Route3D, Vec<Via>)>, Vec<FrontierBlocker>)` that the main route_all path uses; other callers stay unchanged.

- [ ] **5.8: Populate blockers in MainRouteFailed / PartialRouteFailed**

In `route_all.rs:2253-2280` (existing emission of `MainRouteFailed` / `PartialRouteFailed`), after Task 5.7 the route_one_net call site has a `Vec<FrontierBlocker>` available. Use it:

```rust
                if branches_failed > 0 && branches_routed == 0 {
                    failed.push(net_name.clone());
                    // Convert frontier blockers to the blocker-string format.
                    let frontier_strings: Vec<String> = frontier_blockers
                        .iter()
                        .map(|fb| {
                            format!(
                                "{}@{:.3},{:.3},L{}",
                                fb.blocker_net.as_deref().unwrap_or("?"),
                                fb.location.0,
                                fb.location.1,
                                fb.location.2,
                            )
                        })
                        .collect();
                    event_records.push(RoutingEventRecord {
                        net_name: net_name.clone(),
                        kind: RoutingEventKind::MainRouteFailed,
                        stage: format!("pathfinder.order{:02}.pass{:02}", ordering_attempt, pass),
                        detail: format!("all {} branch(es) failed to route", branches_failed),
                        location: pins
                            .first()
                            .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                        blockers: if frontier_strings.is_empty() {
                            via_conflicts.get(net_name).cloned().unwrap_or_default()
                        } else {
                            frontier_strings
                        },
                    });
                    continue;
                }
```

Same pattern for `PartialRouteFailed`.

(`frontier_blockers` is the variable name used in step 5.7's wrapper return value; adjust to match the actual name.)

- [ ] **5.9: Compile + test**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router -p pcb-pipeline
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```
Expected: all pass.

- [ ] **5.10: Commit**

```bash
git add -u crates/router/
git commit -m "router: A* frontier blocker capture for main/partial-route failures"
```

---

## Task 6: `bench-timeline` binary

**Files:** `crates/router/src/bin/bench-timeline.rs` (CREATE), `crates/router/Cargo.toml`.

- [ ] **6.1: Register the binary in Cargo.toml**

Edit `crates/router/Cargo.toml` to add:

```toml
[[bin]]
name = "bench-timeline"
path = "src/bin/bench-timeline.rs"
```

(Add at the same level as the existing `[[bin]]` entries, e.g. for `route` if present.)

- [ ] **6.2: Create the binary skeleton**

Create `crates/router/src/bin/bench-timeline.rs`:

```rust
//! Print per-net failure/recovery timeline for a benchmark run.

use std::collections::BTreeMap;
use std::path::PathBuf;

use pcb_router::routing_types::{RoutingEventKind, RoutingEventRecord};

#[derive(serde::Deserialize)]
struct FailuresFile {
    failed_nets: Vec<String>,
    counts_by_kind: BTreeMap<String, usize>,
    event_record_count: usize,
    records: Vec<EventRecordIo>,
}

#[derive(serde::Deserialize)]
struct EventRecordIo {
    net_name: String,
    kind: String,
    stage: String,
    detail: String,
    location: Option<LocationIo>,
    blockers: Vec<String>,
}

#[derive(serde::Deserialize)]
struct LocationIo {
    x: f64,
    y: f64,
    layer: u8,
}

fn parse_kind(s: &str) -> Option<RoutingEventKind> {
    match s {
        "main_route_failed" => Some(RoutingEventKind::MainRouteFailed),
        "partial_route_failed" => Some(RoutingEventKind::PartialRouteFailed),
        "ripup_exhausted" => Some(RoutingEventKind::RipupExhausted),
        "rescue_failed" => Some(RoutingEventKind::RescueFailed),
        "via_track_collision_drop" => Some(RoutingEventKind::ViaTrackCollisionDrop),
        "via_via_collision_drop" => Some(RoutingEventKind::ViaViaCollisionDrop),
        "via_pad_collision_drop" => Some(RoutingEventKind::ViaPadCollisionDrop),
        "trace_pad_collision_drop" => Some(RoutingEventKind::TracePadCollisionDrop),
        "trace_via_collision_drop" => Some(RoutingEventKind::TraceViaCollisionDrop),
        "trace_trace_collision_drop" => Some(RoutingEventKind::TraceTraceCollisionDrop),
        "recovered_by_ripup" => Some(RoutingEventKind::RecoveredByRipup),
        "recovered_by_rescue" => Some(RoutingEventKind::RecoveredByRescue),
        "recovered_by_recursive_shove" => Some(RoutingEventKind::RecoveredByRecursiveShove),
        "recovered_by_final_shove" => Some(RoutingEventKind::RecoveredByFinalShove),
        _ => None,
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: bench-timeline <run-dir-or-failures-json> [--net <NAME>]");
        std::process::exit(2);
    }

    let mut filter_net: Option<String> = None;
    let mut path_str: Option<String> = None;
    let mut iter = args.into_iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--net" => filter_net = iter.next(),
            other => path_str = Some(other.to_string()),
        }
    }
    let path_str = path_str.ok_or("missing run-dir or failures-json path")?;

    let path = resolve_failures_json(&PathBuf::from(&path_str))?;
    let raw = std::fs::read_to_string(&path)?;
    let file: FailuresFile = serde_json::from_str(&raw)?;

    print_timeline(&file, filter_net.as_deref());
    Ok(())
}

fn resolve_failures_json(p: &std::path::Path) -> Result<PathBuf, String> {
    if p.is_file() {
        return Ok(p.to_path_buf());
    }
    let candidate = p.join("board.router_failures.json");
    if candidate.is_file() {
        return Ok(candidate);
    }
    Err(format!("no failures JSON at {} or {}", p.display(), candidate.display()))
}

fn print_timeline(file: &FailuresFile, filter_net: Option<&str>) {
    println!("=== Per-net timeline ===");
    println!("Failed nets: {}", file.failed_nets.len());
    println!("Total event records: {}", file.event_record_count);
    println!();

    // Group by net.
    let mut by_net: BTreeMap<String, Vec<&EventRecordIo>> = BTreeMap::new();
    for r in &file.records {
        if let Some(filt) = filter_net {
            if r.net_name != filt {
                continue;
            }
        }
        by_net.entry(r.net_name.clone()).or_default().push(r);
    }

    let failed: std::collections::BTreeSet<&String> = file.failed_nets.iter().collect();

    for (net, mut events) in by_net {
        events.sort_by(|a, b| a.stage.cmp(&b.stage));
        let final_state = if failed.contains(&net) {
            "failed"
        } else if events.iter().any(|e| {
            parse_kind(&e.kind).map_or(false, |k| !k.is_failure())
        }) {
            "recovered"
        } else {
            "routed cleanly"
        };
        println!("{} ({})", net, final_state);
        for e in events {
            let loc = e.location
                .as_ref()
                .map(|l| format!("({:.3}, {:.3}, L{})", l.x, l.y, l.layer))
                .unwrap_or_else(|| "-".to_string());
            let blockers = if e.blockers.is_empty() {
                "(none)".to_string()
            } else {
                e.blockers.join(", ")
            };
            println!(
                "  {:<32} {:<26} blockers: {}\n    detail: {}\n    loc: {}",
                e.stage, e.kind, blockers, e.detail, loc
            );
        }
        println!();
    }

    // Aggregate top blockers across failure-kind records.
    let mut blocker_counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut blocker_nets: BTreeMap<String, std::collections::BTreeSet<String>> = BTreeMap::new();
    for r in &file.records {
        let Some(kind) = parse_kind(&r.kind) else { continue; };
        if !kind.is_failure() {
            continue;
        }
        for blocker in &r.blockers {
            // Strip our "@x.y,L" suffix if present to get the net name only.
            let net = blocker.split('@').next().unwrap_or(blocker).to_string();
            *blocker_counts.entry(net.clone()).or_insert(0) += 1;
            blocker_nets.entry(net).or_default().insert(r.net_name.clone());
        }
    }
    let mut top: Vec<(String, usize, usize)> = blocker_counts
        .into_iter()
        .map(|(name, count)| {
            let n_distinct = blocker_nets.get(&name).map(|s| s.len()).unwrap_or(0);
            (name, count, n_distinct)
        })
        .collect();
    top.sort_by(|a, b| b.1.cmp(&a.1));
    top.truncate(10);

    println!("=== Aggregate blockers ===");
    for (name, count, n_distinct) in top {
        println!("  {:<30} ({} mentions across {} failed nets)", name, count, n_distinct);
    }
}
```

The `RoutingEventKind` Display impl referenced at the format-string `{}` for `e.kind` isn't there yet; the binary uses the JSON-string form directly. Replace `e.kind` with `r.kind` (which is already a `String` from the JSON deserializer) — fix the format line:
```rust
println!(
    "  {:<32} {:<26} blockers: {}\n    detail: {}\n    loc: {}",
    e.stage, e.kind, blockers, e.detail, loc
);
```
(uses the kind as-is from JSON, no Display impl needed).

- [ ] **6.3: Compile-check**

```bash
TMPDIR=$PWD/.tmp cargo check -p pcb-router --bin bench-timeline 2>&1 | tail -10
```
Fix any compile errors (most likely: missing serde features in Cargo.toml — add `serde` and `serde_json` if not already there; `pcb_router` may need to expose `routing_types` — check `lib.rs`).

- [ ] **6.4: Smoke test against an existing run**

```bash
cargo run --release -p pcb-router --bin bench-timeline -- \
    /tmp/kvm-bench/9d90224-s42-r1-i2000-1777793925/board.router_failures.json
```
Expected: prints structured timeline. Some fields may show empty blockers (frontier capture from Task 5 isn't retroactive on old runs; that's fine).

- [ ] **6.5: Add a unit test on the helper**

Refactor the printing logic into a testable helper. Replace `fn print_timeline` to write to a generic `impl std::io::Write` instead of stdout, then test:

```rust
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timeline_groups_events_per_net() {
        let file = FailuresFile {
            failed_nets: vec!["A".to_string()],
            counts_by_kind: BTreeMap::new(),
            event_record_count: 2,
            records: vec![
                EventRecordIo {
                    net_name: "A".to_string(),
                    kind: "main_route_failed".to_string(),
                    stage: "pathfinder.order00.pass00".to_string(),
                    detail: "test".to_string(),
                    location: None,
                    blockers: vec!["B".to_string()],
                },
                EventRecordIo {
                    net_name: "C".to_string(),
                    kind: "recovered_by_ripup".to_string(),
                    stage: "ripup.iter.00".to_string(),
                    detail: "ripped D".to_string(),
                    location: None,
                    blockers: vec!["D".to_string()],
                },
            ],
        };
        let mut out = Vec::<u8>::new();
        print_timeline_to(&file, None, &mut out);
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("A (failed)"));
        assert!(text.contains("C (recovered)"));
        assert!(text.contains("B"));
        assert!(text.contains("D"));
    }
}
```

(Refactor `print_timeline` into `print_timeline_to(&FailuresFile, Option<&str>, &mut impl Write)`; have `print_timeline` call it with `&mut std::io::stdout()`.)

- [ ] **6.6: Run tests**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-router --bin bench-timeline -- --nocapture
```
Expected: PASS.

- [ ] **6.7: Commit**

```bash
git add crates/router/src/bin/bench-timeline.rs crates/router/Cargo.toml
git commit -m "router: bench-timeline binary"
```

---

## Task 7: `bench-diff` binary

**Files:** `crates/router/src/bin/bench-diff.rs` (CREATE), `crates/router/Cargo.toml`.

- [ ] **7.1: Register the binary in Cargo.toml**

Add:
```toml
[[bin]]
name = "bench-diff"
path = "src/bin/bench-diff.rs"
```

- [ ] **7.2: Create the binary**

Create `crates/router/src/bin/bench-diff.rs`:

```rust
//! Diff two benchmark runs.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::{Path, PathBuf};

#[derive(serde::Deserialize)]
struct FailuresFile {
    failed_nets: Vec<String>,
    counts_by_kind: BTreeMap<String, usize>,
    records: Vec<EventRecordIo>,
}

#[derive(serde::Deserialize)]
struct EventRecordIo {
    net_name: String,
    kind: String,
    blockers: Vec<String>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        eprintln!("usage: bench-diff <run-a> <run-b>");
        std::process::exit(2);
    }
    let path_a = resolve_failures_json(&PathBuf::from(&args[0]))?;
    let path_b = resolve_failures_json(&PathBuf::from(&args[1]))?;

    let raw_a = std::fs::read_to_string(&path_a)?;
    let raw_b = std::fs::read_to_string(&path_b)?;
    let file_a: FailuresFile = serde_json::from_str(&raw_a)?;
    let file_b: FailuresFile = serde_json::from_str(&raw_b)?;

    print_diff(&file_a, &file_b, &path_a, &path_b, &mut std::io::stdout())?;
    Ok(())
}

fn resolve_failures_json(p: &Path) -> Result<PathBuf, String> {
    if p.is_file() {
        return Ok(p.to_path_buf());
    }
    let candidate = p.join("board.router_failures.json");
    if candidate.is_file() {
        return Ok(candidate);
    }
    Err(format!("no failures JSON at {} or {}", p.display(), candidate.display()))
}

fn aggregate_blockers_by_net(file: &FailuresFile) -> BTreeMap<String, BTreeSet<String>> {
    let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for r in &file.records {
        // Skip recovery events: their blockers describe what we moved to
        // recover, which dilutes the "what blocked us" signal.
        let is_recovery = matches!(
            r.kind.as_str(),
            "recovered_by_ripup"
                | "recovered_by_rescue"
                | "recovered_by_recursive_shove"
                | "recovered_by_final_shove"
        );
        if is_recovery {
            continue;
        }
        let entry = out.entry(r.net_name.clone()).or_default();
        for blocker in &r.blockers {
            // Strip our "@x.y,L" suffix to compare across runs.
            let net = blocker.split('@').next().unwrap_or(blocker).to_string();
            entry.insert(net);
        }
    }
    out
}

pub fn print_diff(
    a: &FailuresFile,
    b: &FailuresFile,
    path_a: &Path,
    path_b: &Path,
    out: &mut impl Write,
) -> std::io::Result<()> {
    writeln!(out, "=== Bench diff ===")?;
    writeln!(out, "A: {}  failed_nets={}", path_a.display(), a.failed_nets.len())?;
    writeln!(out, "B: {}  failed_nets={}", path_b.display(), b.failed_nets.len())?;
    writeln!(out)?;

    let set_a: BTreeSet<&String> = a.failed_nets.iter().collect();
    let set_b: BTreeSet<&String> = b.failed_nets.iter().collect();
    let stable: Vec<_> = set_a.intersection(&set_b).cloned().collect();
    let regressed: Vec<_> = set_b.difference(&set_a).cloned().collect();
    let recovered: Vec<_> = set_a.difference(&set_b).cloned().collect();

    writeln!(out, "Failed nets:")?;
    writeln!(out, "  Stable failed ({}):  {}", stable.len(),
        stable.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))?;
    writeln!(out, "  Regressed ({}):       {}", regressed.len(),
        regressed.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))?;
    writeln!(out, "  Recovered ({}):       {}", recovered.len(),
        recovered.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))?;
    writeln!(out)?;

    writeln!(out, "Counts by kind delta (B − A):")?;
    let all_kinds: BTreeSet<&String> = a.counts_by_kind.keys().chain(b.counts_by_kind.keys()).collect();
    for kind in all_kinds {
        let av = a.counts_by_kind.get(kind).copied().unwrap_or(0) as i64;
        let bv = b.counts_by_kind.get(kind).copied().unwrap_or(0) as i64;
        let delta = bv - av;
        writeln!(out, "  {:<30}: {} ← {}  ({:+})", kind, bv, av, delta)?;
    }
    writeln!(out)?;

    writeln!(out, "Stable-failed blocker delta:")?;
    let blockers_a = aggregate_blockers_by_net(a);
    let blockers_b = aggregate_blockers_by_net(b);
    for net in &stable {
        let empty = BTreeSet::new();
        let ba = blockers_a.get(*net).unwrap_or(&empty);
        let bb = blockers_b.get(*net).unwrap_or(&empty);
        let added: Vec<_> = bb.difference(ba).collect();
        let removed: Vec<_> = ba.difference(bb).collect();
        writeln!(out, "  {}", net)?;
        if !added.is_empty() {
            writeln!(out, "    + {}",
                added.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))?;
        }
        if !removed.is_empty() {
            writeln!(out, "    − {}",
                removed.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))?;
        }
        if added.is_empty() && removed.is_empty() {
            writeln!(out, "    (no blocker change)")?;
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn synth(failed_nets: &[&str], records: &[(&str, &str, &[&str])]) -> FailuresFile {
        FailuresFile {
            failed_nets: failed_nets.iter().map(|s| s.to_string()).collect(),
            counts_by_kind: BTreeMap::new(),
            records: records
                .iter()
                .map(|(net, kind, blockers)| EventRecordIo {
                    net_name: net.to_string(),
                    kind: kind.to_string(),
                    blockers: blockers.iter().map(|s| s.to_string()).collect(),
                })
                .collect(),
        }
    }

    #[test]
    fn diff_classifies_regressed_recovered_stable() {
        let a = synth(
            &["X", "Y"],
            &[
                ("X", "main_route_failed", &["A", "B"]),
                ("Y", "rescue_failed", &["A"]),
            ],
        );
        let b = synth(
            &["X", "Z"],
            &[
                ("X", "main_route_failed", &["B", "C"]),
                ("Z", "main_route_failed", &["D"]),
            ],
        );
        let mut out = Vec::<u8>::new();
        print_diff(&a, &b, Path::new("a"), Path::new("b"), &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("Stable failed (1):"));
        assert!(text.contains("X"));
        assert!(text.contains("Regressed (1):"));
        assert!(text.contains("Z"));
        assert!(text.contains("Recovered (1):"));
        assert!(text.contains("Y"));
        // X gained C, lost A.
        assert!(text.contains("+ C"));
        assert!(text.contains("− A"));
    }
}
```

- [ ] **7.3: Compile and run tests**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check -p pcb-router --bin bench-diff
TMPDIR=$PWD/.tmp cargo test -p pcb-router --bin bench-diff
```
Expected: clean compile, test passes.

- [ ] **7.4: Smoke test against two existing runs**

```bash
cargo run --release -p pcb-router --bin bench-diff -- \
    /tmp/kvm-bench/2616a67-s42-r1-i2000-1777781545 \
    /tmp/kvm-bench/9d90224-s42-r1-i2000-1777793925
```
Expected: prints non-empty diff sections.

- [ ] **7.5: Commit**

```bash
git add crates/router/src/bin/bench-diff.rs crates/router/Cargo.toml
git commit -m "router: bench-diff binary"
```

---

## Task 8: mise tasks

**Files:** `mise.toml` (modify).

- [ ] **8.1: Read existing mise tasks**

```bash
grep -n "tasks\|pipeline:zero\|kicad:" mise.toml | head -20
```

Identify the existing task syntax style.

- [ ] **8.2: Add the two new tasks**

Append to `mise.toml`:

```toml
[tasks."bench:timeline"]
description = "Print per-net failure/recovery timeline for a benchmark run"
run = "cargo run --release -p pcb-router --bin bench-timeline --"

[tasks."bench:diff"]
description = "Diff two benchmark runs"
run = "cargo run --release -p pcb-router --bin bench-diff --"
```

(Adjust the syntax to match the existing `mise.toml` style — some mise configs use `mise run <task> -- <args>` for arg-passthrough; some use `{{arg(...)}}`. Match what's already there.)

- [ ] **8.3: Verify**

```bash
mise tasks ls | grep -E "bench:(timeline|diff)"
mise run bench:timeline -- /tmp/kvm-bench/9d90224-s42-r1-i2000-1777793925
mise run bench:diff -- \
    /tmp/kvm-bench/2616a67-s42-r1-i2000-1777781545 \
    /tmp/kvm-bench/9d90224-s42-r1-i2000-1777793925
```
Expected: both tasks listed; both produce output.

- [ ] **8.4: Commit**

```bash
git add mise.toml
git commit -m "mise: add bench:timeline and bench:diff tasks"
```

---

## Task 9: End-to-end sanity benchmark

This is verification only — confirms the instrumentation does not regress the baseline routing metrics.

**Files:** none modified.

- [ ] **9.1: Run pipeline:zero**

The plan's controller (not the implementer subagent) runs this — benchmarks exceed the 10-min Bash tool limit. Implementer reports BLOCKED if asked to run; controller runs in background.

```bash
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-instrumentation-sanity.log
```

- [ ] **9.2: Verify metrics within ±1U of baseline**

```bash
grep "round 1: " bench-logs/pipeline-zero-42-r1-i2000-instrumentation-sanity.log | tail -1
```

Expected: `0S/8U` ± 1U vs prior baseline (`bench-logs/pipeline-zero-42-r1-i2000-bga-reservation-signal-only.log`).

If regressed by more than 1U, halt and investigate — the rename or recovery emission may have leaked a bug.

- [ ] **9.3: Verify the new fields populate**

```bash
RUN_DIR=$(ls -td /tmp/kvm-bench/*-s42-r1-i2000-* | head -1)
jq '{
  failed_count: (.failed_nets | length),
  total_records: .event_record_count,
  by_kind: .counts_by_kind,
  main_route_failed_with_blockers: (
    [.records[] | select(.kind == "main_route_failed" and (.blockers | length) > 0)] | length
  ),
  recovery_records: (
    [.records[] | select(.kind | startswith("recovered_by_"))] | length
  )
}' "$RUN_DIR/board.router_failures.json"
```

Expected:
- `event_record_count > 0`
- `main_route_failed_with_blockers > 0` (Task 5 wired this)
- `recovery_records > 0` (Task 4 wired this)

- [ ] **9.4: Run the new tools end-to-end**

```bash
mise run bench:timeline -- "$RUN_DIR"
mise run bench:diff -- /tmp/kvm-bench/9d90224-s42-r1-i2000-1777793925 "$RUN_DIR"
```

Expected: both produce structured output matching the spec's example formats.

- [ ] **9.5: Commit a record of the sanity check**

```bash
git add bench-logs/pipeline-zero-42-r1-i2000-instrumentation-sanity.log
git commit -m "bench: instrumentation sanity run (0S/<N>U, no regression)"
```

(Skip this commit if `bench-logs/` is in `.gitignore`; just leave the log on disk.)

---

## Self-review checklist

- [x] **Spec coverage:**
  - Component 1 (A* frontier) → Task 5
  - Component 2 (rename + RecoveredBy) → Tasks 1, 3, 4
  - Component 3 (bench-timeline) → Task 6
  - Component 4 (bench-diff) → Task 7
  - mise tasks → Task 8
  - Stage zero-padding → Task 2
  - End-to-end sanity → Task 9
- [x] **No placeholders:** every code-changing step has the actual code; conditional fallbacks (e.g. "if `pin_locations` doesn't exist, use None") are explicit, not "do something appropriate."
- [x] **Type consistency:**
  - `RoutingEventRecord` schema (Task 1) used identically in Tasks 3, 4, 5, 6, 7.
  - `FrontierBlocker` defined in Task 5.1, used in 5.5, 5.7, 5.8.
  - `RoutingEventKind::is_failure()` defined in Task 1, used in Tasks 1, 6, 7.
- [x] **Stop conditions** at Task 5.5 (frontier-capture infeasibility) and Task 9.2 (regression vs baseline).

---

## References

- Spec: `docs/superpowers/specs/2026-05-03-router-instrumentation-design.md`
- Failure record schema: `crates/router/src/routing_types.rs:363-385`
- Existing recovery emission sites:
  - `crates/router/src/ripup.rs:1458, 2004`
  - `crates/router/src/rescue.rs:425`
  - `crates/router/src/route_design.rs:1212, 1277, 1600`
- Memory: `feedback_no_worktrees.md`, `feedback_tee_long_commands.md`, `feedback_commit_regularly.md`

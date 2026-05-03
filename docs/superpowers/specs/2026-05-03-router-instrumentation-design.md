# Router instrumentation — design

**Date:** 2026-05-03
**Owner:** Josh
**Goal:** Enrich the router's failure-record JSON so that for any failed net we can answer where it failed, what blocked it, and how the run differs from a prior benchmark — without inspecting raw eprintln logs by hand.

## Background

`pipeline:zero` already writes `board.router_failures.json` with `RoutingFailureRecord` entries for each failure event, plus a `BlockerOracle` of accumulated (blocked, blocker, kind, location) facts. Today it falls short in three places:

1. `MainRouteFailed` / `PartialRouteFailed` records have `blockers: []`. We know A* gave up but not what it hit.
2. Recovery events (`ripup: <NET> recovered by ripping <BLOCKER>`, etc.) are stderr-only — not in the JSON, so per-net timelines are incomplete.
3. Comparing two runs is manual `jq` archaeology.

A failed architectural critique (see `feedback_hardening_pass_loadbearing.md`) showed that surface-level analysis misled us. This spec adds the instrumentation needed to make the next critique data-driven.

## Scope

In scope:
- A* frontier blocker capture for `MainRouteFailed` / `PartialRouteFailed`.
- `RecoveredBy*` event-kind variants emitted from ripup, rescue, recursive-shove, and final-shove sites.
- Two new binaries: `bench-timeline` (per-net chronological events) and `bench-diff` (two-run set + delta diff).
- Rename `RoutingFailureKind` → `RoutingEventKind` and `RoutingFailureRecord` → `RoutingEventRecord` (the type now covers both failures and recoveries).

Out of scope:
- Frontend visualization / dashboard (deferred; user only needs JSON + CLI output today).
- A* inner-loop trace (top-K expansions, near-miss paths).
- Multi-run history-aware analysis.
- Any change to placement, routing, or DRC algorithms.

## Architecture

All code lives in `crates/router/`. Three additions:

```
crates/router/
  src/
    routing_types.rs      ── rename + 4 new event kinds
    astar_3d.rs           ── frontier blocker extraction on failure
    route_one_net.rs      ── propagate frontier blockers up
    route_all.rs           ── populate blockers in main/partial-failed records
    ripup.rs              ── emit RecoveredByRipup records
    rescue.rs             ── emit RecoveredByRescue records
    route_design.rs       ── emit RecoveredByRecursiveShove / RecoveredByFinalShove
    blocker_oracle.rs     ── exclude recovery events from facts
    routing_result.rs     ── JSON serialization (renamed field)
    bin/
      bench-timeline.rs   ── NEW
      bench-diff.rs       ── NEW
mise.toml                  ── two new tasks
```

## Component 1 — A* frontier blocker capture

### Where
`crates/router/src/astar_3d.rs`. The 3D product-graph A* returns `Option<Path>` today; on failure it now returns frontier-blocker information.

### New types
```rust
#[derive(Clone, Debug)]
pub struct FrontierBlocker {
    pub blocker_net: Option<String>,  // None for unowned/board-edge obstacles
    pub location: (f64, f64, u8),     // (x, y, layer) of the rejected neighbor
    pub count: usize,                  // how many top-K frontier states hit this blocker
}

pub enum AStarFailure {
    NoPath { frontier_blockers: Vec<FrontierBlocker> },
    BudgetExhausted { frontier_blockers: Vec<FrontierBlocker> },
}
```

### Extraction algorithm
On A* failure exit:
1. Take top `FRONTIER_TOP_K = 8` open-set states by `f_score` ascending.
2. For each frontier state, enumerate its outgoing neighbor edges.
3. For each rejected neighbor edge, ask `LayeredObstacles` which obstacle's geometry caused the rejection. Capture owner net via the existing per-obstacle `net_name` field.
4. Skip obstacles owned by the routing net (we don't block ourselves).
5. Aggregate (blocker_net, quantized location) → count. Sort by count descending; keep top `FRONTIER_REPORT_LIMIT = 6`.

The two constants live in `astar_3d.rs` as `pub const`s so tests can reference them.

### Plumbing
- `astar_3d` failure return: today A* returns `Option<Path>` from internal helpers; on failure the new path returns `(None, frontier_blockers: Vec<FrontierBlocker>)` or an enum. The exact shape of the return type is an implementation detail — the constraint is that `route_one_net_3d` callers can access the frontier blockers when A* returns no path.
- `route_one_net_3d` accepts the failure and returns it to its caller.
- `route_all.rs:2253-2270` (existing emission of `MainRouteFailed` / `PartialRouteFailed`) populates `blockers` from `frontier_blockers`. Format: `format!("{}@{:.3},{:.3},L{}", net.unwrap_or("?"), x, y, layer)` so each entry uniquely identifies blocker net + position + layer.

### Performance
~80 A* failures per benchmark × 8 frontier states × 6 neighbors ≈ 4000 obstacle queries. Negligible. Only runs on failure paths.

### Risk
If `LayeredObstacles` doesn't expose "which obstacle rejected this segment," we add a thin query method:
```rust
pub fn first_blocking_obstacle_on_layer(
    &self, x1: f64, y1: f64, x2: f64, y2: f64, layer: u8, ignore_net: Option<&str>,
) -> Option<&Obstacle>;
```
that re-walks the obstacle index for the rejected edge. Same cost as the original legality check; cheap.

### Test
`astar_frontier_blockers_identifies_dominant_obstacle_net`: synthetic A* problem with one committed route blocking the goal corridor; assert frontier_blockers contains the blocker's net name with count > 0.

`astar_frontier_blockers_handles_budget_exhaustion_path`: a search that exhausts node budget rather than running out of frontier; assert `BudgetExhausted` returned and `frontier_blockers` is non-empty.

## Component 2 — RecoveredBy event records + rename

### Rename
`RoutingFailureKind` → `RoutingEventKind`. `RoutingFailureRecord` → `RoutingEventRecord`. Field `failure_records` → `event_records`. JSON key `failure_record_count` → `event_record_count`. The `failed_nets` array stays (it's still meaningfully named — derived from failure-kind events).

`BlockerOracle::record_failure_record` → `record_event`. Add a guard: recovery events do not record blocker facts.

```rust
pub fn record_event(&mut self, record: &RoutingEventRecord) {
    if matches!(
        record.kind,
        RoutingEventKind::RecoveredByRipup
            | RoutingEventKind::RecoveredByRescue
            | RoutingEventKind::RecoveredByRecursiveShove
            | RoutingEventKind::RecoveredByFinalShove
    ) {
        return;
    }
    // existing body
}
```

### New variants
```rust
pub enum RoutingEventKind {
    // existing failure kinds unchanged
    MainRouteFailed,
    PartialRouteFailed,
    RescueFailed,
    RipupExhausted,
    TracePadCollisionDrop,
    TraceTraceCollisionDrop,
    ViaPadCollisionDrop,
    ViaTrackCollisionDrop,

    // NEW recovery kinds
    RecoveredByRipup,
    RecoveredByRescue,
    RecoveredByRecursiveShove,
    RecoveredByFinalShove,
}
```

### Emission sites

| Source | Eprintln (existing) | New record |
|---|---|---|
| `ripup.rs` | `ripup: <NET> recovered by ripping <BLOCKER>` | `RecoveredByRipup`, blockers: vec![blocker], detail: format!("ripped {}", blocker), stage: "ripup.iter.NN" |
| `ripup.rs` | `ripup: <NET> recovered by ripping <A> + <B> (multi-blocker)` | `RecoveredByRipup`, blockers: vec![A, B], detail: format!("ripped {} + {} (multi-blocker)", A, B), stage: "ripup.iter.NN" |
| `rescue.rs` | `rescue: <NET> re-routed (X segs, Y vias)` | `RecoveredByRescue`, blockers: rebuild_order, detail: "X segs, Y vias", stage: "diff-pair-rescue" or "rescue" |
| `route_design.rs` | `recursive-shove: <NET> recovered by moving <BLOCKER>` | `RecoveredByRecursiveShove`, blockers: vec![blocker], detail: "moved <blocker>" |
| `route_design.rs` | `final-shove: <NET> recovered by displacing blockers` | `RecoveredByFinalShove`, blockers: displaced_set, detail: "displaced N blockers" |

### `location` for recovery records
Set to the recovered net's first pin position. Not load-bearing; required by schema. Comment notes that location is approximate for recovery events.

### Stage zero-padding
The `bench-timeline` builder (component 3) sorts events lexicographically by `stage`. Iteration counts in stage strings must zero-pad: `"ripup.iter.00"`, `"ripup.iter.01"`. Search for `format!("ripup.iter.{}"`, `format!("pathfinder.order{}.pass{}"`, etc., and apply `:02` formatting. About 5 sites.

### Tests
- `ripup_emits_recovered_by_ripup_record` — synthetic 2-net rip-and-recover; assert `event_records` contains `RecoveredByRipup`.
- `rescue_emits_recovered_by_rescue_record` — synthetic rescue scenario.
- `recursive_shove_emits_recovered_by_recursive_shove_record` — synthetic shove scenario.
- `final_shove_emits_recovered_by_final_shove_record`.
- `recovery_records_excluded_from_blocker_oracle` — emit a recovery record, query oracle, assert no facts derived.

## Component 3 — bench-timeline binary

### Inputs
Path to a run directory or directly to `board.router_failures.json`. Optional `--net <NAME>` flag to print only one net.

### Output (stdout, plain text)

```
=== Per-net timeline ===
Run: /tmp/kvm-bench/<sha>-s42-r1-i2000-<ts>
Result: 0S/8U, 197 traces, 194 vias

CSI_D1N (failed)
  pathfinder.order0.pass0      MainRouteFailed       blockers: CSI_D1P, CSI_D0P     loc: (41.404, 45.874, L1)
  diff-pair-rescue              RescueFailed          blockers: 24 cluster combos    loc: (41.404, 45.874, L0)
  recursive-shove               RescueFailed          ...
  final state: failed

HDMID1P (recovered)
  pathfinder.order0.pass0      PartialRouteFailed    blockers: HDMID0P, CEC         loc: (...)
  ripup.iter.00                 RecoveredByRipup      ripped: CEC
  final state: routed

[...]

=== Aggregate blockers ===
Top blocker nets across all failure events:
  HDMID0P    (47 mentions across 5 failed nets)
  CSI_D0P    (33 mentions across 4 failed nets)
  ...
```

### Algorithm
Group `event_records` by `net_name`; sort each group lexicographically by `stage`. Determine `final state`:
- If the net's last event is a `RecoveredBy*`, → "recovered".
- If the net is in `failed_nets`, → "failed".
- Otherwise, → "routed cleanly" (no events emitted).

Aggregate blockers: collect all blocker strings across failure-kind records; count occurrences per (extracted blocker_net); sort desc; take top 10.

### Test
`bench_timeline_groups_events_per_net`: synthesize a small `RoutingResult` JSON in-memory with 2 nets and a recovery event; capture stdout from the binary's main fn (or its core helper); assert grouped output matches expected.

## Component 4 — bench-diff binary

### Inputs
Two paths to run dirs (or two `board.router_failures.json` files).

### Output (stdout, plain text)

```
=== Bench diff ===
A: /tmp/kvm-bench/<sha-a>-s42-r1-i2000-<ts-a>   0S/10U  201 traces  203 vias
B: /tmp/kvm-bench/<sha-b>-s42-r1-i2000-<ts-b>   0S/8U   197 traces  194 vias

Failed nets:
  Stable failed (4): CSI_D1N, HDMID0N, HDMID1N, DDC_SDA
  Regressed (1):    HDMID1P
  Recovered (3):    CSI_CKN, HDMICP, USB_CC1

Counts by kind delta (B − A):
  main_route_failed:     62 ← 93     (-31)
  partial_route_failed:  19 ← 19      (0)
  ...

Stable-failed blocker delta:
  CSI_D1N
    + CSI_D1P, /hdmi/AVDD12_FILT
    − CSI_D0N, /atx/PWR_BTN_DRIVE
  ...
```

### Algorithm
- `failed_nets` set diff: stable / regressed / recovered.
- `counts_by_kind` per-key delta.
- Stable-failed blocker delta: union of `blockers[]` across each net's failure-kind records (excludes recovery events).

### Test
`bench_diff_classifies_regressed_recovered_stable`: two synthetic JSONs with known overlap; assert output classification matches.

### Error handling
Both binaries exit non-zero with a clear stderr message if:
- Input path doesn't exist or isn't readable.
- JSON deserialization fails (incompatible schema or corrupted file).
- For `bench-diff`, the two inputs report different `seed` / `rounds` / `max-iters` (warn but still proceed; user may legitimately want to compare different parameter sets).

## mise tasks

```toml
[tasks."bench:timeline"]
description = "Print per-net failure/recovery timeline for a benchmark run"
run = "cargo run --release --bin bench-timeline -- {{arg(name='run_dir')}}"

[tasks."bench:diff"]
description = "Diff two benchmark runs"
run = "cargo run --release --bin bench-diff -- {{arg(name='run_a')}} {{arg(name='run_b')}}"
```

## Verification protocol

**Per-component:**
- `cargo fmt --all`.
- `TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib` — all ~228 existing tests + the new component tests pass.
- `TMPDIR=$PWD/.tmp cargo test -p pcb-router --bins` — binary tests pass.
- `TMPDIR=$PWD/.tmp cargo check -p pcb-router -p pcb-pipeline`.

**End-to-end sanity:**
1. `mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-instrumentation-sanity.log` completes cleanly with same metrics as prior baseline (within ±1U).
2. `mise run bench:timeline /tmp/kvm-bench/<run-id>` prints non-trivial output with populated blockers.
3. `mise run bench:diff <prior-run> <new-run>` produces non-empty diff sections.

**Stop condition:** if `pipeline:zero` regresses by more than 1U vs the prior 0S/8U baseline, halt — instrumentation should be additive only.

**Determinism:** instrumentation must preserve byte-identical `board.kicad_pcb` output. Verify with two consecutive runs at the same SHA — diff their `board.kicad_pcb` files.

## Out of scope (deferred)

- Frontend dashboard / per-net visualization on layer SVGs.
- A* inner-loop trace (top-K expansions, near-miss paths) gated by `--trace-net <NAME>`.
- History-aware multi-run analysis (flaky-vs-stable classification).
- JSON output mode for `bench-diff` / `bench-timeline`.

## References

- `crates/router/src/routing_types.rs` lines 364-401 (existing `RoutingFailureKind` / `RoutingFailureRecord`).
- `crates/router/src/blocker_oracle.rs` (existing `BlockerOracle`).
- Latest baseline: `bench-logs/pipeline-zero-42-r1-i2000-bga-reservation-signal-only.log` (0S/8U).
- Memory: `feedback_hardening_pass_loadbearing.md` (why we need data, not architecture-from-priors).

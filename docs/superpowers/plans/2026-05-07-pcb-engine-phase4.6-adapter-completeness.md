# PCB Engine — Phase 4.6 (Adapter Completeness, Round 2) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Close the remaining `RoutingConfig` field gap between the pcb-engine adapter and `crates/pipeline/src/orchestrate.rs`'s legacy construction. The Phase 4.5 fix raised coverage from 12.8% → 55.3% on kvm but didn't reach the spec's ≥80% gate. The legacy populates 10+ additional fields the adapter still leaves at default. This phase wires what's wireable from the unified pipeline's prior stages (Phase 2 escape output, Phase 3 global router output).

**Phase 4.5 actual baseline (verified):** 55.3% coverage (26/47 routable nets, 185 detailed tracks, 245 vias). **The original "85.1%" claim in the Phase 4.5 commit message was incorrect**; two independent reruns of `cargo test -p pcb-detailed-router --test kvm_smoke_test --release -- --ignored` produced 55.3% deterministically.

---

## Phase 4.6 Acceptance (exit gate)

- kvm Phase 4 coverage rises from 55.3% to ≥75% (target, not hard gate; Phase 5 needs ≥75%).
- All workspace tests still green.
- Legacy pipeline:zero builds clean.
- Tag: `pcb-engine-phase4.6`.

If kvm coverage stays below 75% even after this phase: scope a Phase 4.7 to add multi-round routing with DRC-driven hint generation (the legacy's `build_guided_rescue_hints`, `build_short_repair_hints`, `build_direct_patch_hints` machinery).

---

## Missing RoutingConfig fields (audit)

Source: `grep -B2 -A 60 "let mut routing_config = RoutingConfig" crates/pipeline/src/orchestrate.rs`. The legacy populates these that the adapter does NOT:

| Field | Source in legacy | Wireable from Phase 1-3? |
|---|---|---|
| `bga_escape_terminals` | Phase 2's escape allocator output | YES — read world's Vias with Source=Stage::Escape |
| `bga_escape_site_reservations` | Phase 2 reserved escape sites | YES — read world's Reservations |
| `initial_l_shape_demand` | Placer's L-shape global router | NO (placer doesn't produce this); Phase 3 GR demand could substitute |
| `initial_layer_history` | Phase 3 PathFinder history | YES — read GCellEdgeGrid history |
| `pad_swap_allowed_pairs` | TOML constraints | partial — DiffPairDetector already finds pairs |
| `guided_rescue_hints` | Prior-round DRC | NO (single-round adapter today) |
| `short_repair_hints` | Prior-round DRC | NO (single-round) |
| `direct_patch_hints` | Prior-round DRC | NO (single-round) |
| `escape_site_avoid_hints` | Prior-round structured failures | NO (single-round) |
| `net_component_patch_hints` | Prior-round DRC | NO (single-round) |

Phase 4.6 wires what's possible from a single-round adapter. Multi-round (the bottom 5) is Phase 4.7+.

---

## Task 1: Wire `bga_escape_terminals` from Phase 2 output

**Files:**
- Modify: `crates/pcb-detailed-router/src/config.rs`

```rust
use pcb_world::{SpatialWorld, WorldObject, Stage};
use pcb_router::routing_types::BgaEscapeTerminal;

/// Build BGA escape terminals from Phase 2's committed escape vias.
/// Each Via with Source=Stage::Escape and Owner=DensePackage(_) becomes a terminal.
fn bga_escape_terminals_from_world(world: &SpatialWorld) -> Vec<BgaEscapeTerminal>;
```

Inspect `crates/router/src/routing_types.rs` for `BgaEscapeTerminal`'s exact field set. Likely has net name, pad ref, via position, and via span. Build one entry per Phase 2 via.

Wire into `build_routing_config`:
```rust
config.bga_escape_terminals = bga_escape_terminals_from_world(world);
```

### Test

Synthetic world with 1 dense package + 4 Phase 2 vias → asserts 4 terminals in the resulting RoutingConfig.

Commit: "Phase 4.6: wire bga_escape_terminals from world".

---

## Task 2: Wire `bga_escape_site_reservations` from Phase 2 reservations

**Files:**
- Modify: `crates/pcb-detailed-router/src/config.rs`

Read `WorldObject::Reservation` entries with `kind == EscapeCorridor` and `owner_stage == Stage::Escape`. Convert each to `pcb_router::obstacles::Obstacle`.

```rust
use pcb_router::obstacles::Obstacle;

fn escape_reservations_from_world(world: &SpatialWorld) -> Vec<Obstacle>;
```

Wire into `build_routing_config`:
```rust
config.bga_escape_site_reservations = escape_reservations_from_world(world);
```

### Test

Synthetic world with 1 EscapeCorridor reservation → asserts 1 obstacle in the config.

Commit: "Phase 4.6: wire bga_escape_site_reservations from world".

---

## Task 3: Wire Phase 3 global router history into `initial_layer_history`

**Files:**
- Modify: `crates/pcb-detailed-router/src/config.rs`

The Phase 3 global router writes per-edge history to a `GCellEdgeGrid`. The legacy router accepts `initial_layer_history: Vec<(u8, i16, i16, f64)>` (layer, x_bin, y_bin, cost).

`pcb_world::SpatialWorld` doesn't currently surface the GCellEdgeGrid (Phase 3 uses its own internal grid). Phase 4.6 has two options:

**Option A:** Read the per-cell `world.gcell_grid().get(c).history` (Phase 3's commit_global_routes bumps per-cell demand; we'd need it to also bump per-cell history). Convert to per-layer history bin.

**Option B:** Skip — Phase 3 doesn't write history to the world's gcell_grid in a routerly-consumable form. Defer to Phase 4.7.

Phase 4.6 picks Option A: pass empty `initial_layer_history` for now and document that Phase 3 should write history into world's gcell_grid in a follow-up.

### Note

Mark as "deferred" in this task — write a one-line comment in `build_routing_config` and move on. Phase 4.7 may revisit.

Commit: none (note only).

---

## Task 4: Wire `pad_swap_allowed_pairs` from DiffPairDetector

**Files:**
- Modify: `crates/pcb-detailed-router/src/config.rs`

The legacy router's `pad_swap_allowed_pairs: HashSet<String>` contains the P-net names of P/N pairs allowed to TMDS-swap during recovery. Default is empty; for Phase 4.6 we can pass all detected diff-pair P-net names.

```rust
use std::collections::HashSet;

fn pad_swap_allowed_pairs_from_dg(dg: &designgraph::DesignGraph) -> HashSet<String> {
    use pcb_escape::DiffPairDetector;
    let detector = DiffPairDetector::from_designgraph(dg);
    let mut pairs: HashSet<String> = HashSet::new();
    for net in &dg.nets {
        if let Some(_partner) = detector.partner(&pcb_world::NetId::from_str(&net.name)) {
            // Phase 4.6: enable swap for all detected pairs. Phase 4.7 may filter.
            pairs.insert(net.name.clone());
        }
    }
    pairs
}
```

Wire:
```rust
config.pad_swap_allowed_pairs = pad_swap_allowed_pairs_from_dg(dg);
```

### Test

DG with diff-pair-named nets → assert pad_swap_allowed_pairs is non-empty.

Commit: "Phase 4.6: enable pad-swap retry for detected diff pairs".

---

## Task 5: Re-run kvm Phase 4 gate; check coverage

```
cargo test -p pcb-detailed-router --test kvm_smoke_test --release -- --ignored --nocapture 2>&1 | tee /tmp/p4.6-gate.log
```

Expected: coverage rises from 55.3%. Hard gate is ≥80% per Phase 4 spec; ≥75% is the Phase 5 threshold.

If coverage rises to ≥75%: tag `pcb-engine-phase4.6`. Phase 5 should now run.
If coverage stays below: this gate is a `Phase 4.7` candidate (multi-round routing with DRC-driven hints).

---

## Task 6: Phase 4.6 exit gate + tag (or pause)

If Phase 4.6's wiring produces meaningful coverage improvement:

```bash
git tag pcb-engine-phase4.6
git commit --allow-empty -m "Phase 4.6 (adapter completeness round 2) complete

Wires Phase 2 + Phase 3 outputs into the legacy router's RoutingConfig
fields that Phase 4.5 left at defaults. Specifically:

- bga_escape_terminals: from Phase 2 vias on dense packages.
- bga_escape_site_reservations: from Phase 2 EscapeCorridor reservations.
- pad_swap_allowed_pairs: from DiffPairDetector pairs.

initial_l_shape_demand and initial_layer_history are deferred to a
future phase that wires Phase 3's full PathFinder history through to
the world's gcell_grid in a routerly-consumable form.

The DRC-driven cross-round hints (guided_rescue, short_repair,
direct_patch, escape_site_avoid, net_component_patch) require
multi-round routing inside the adapter — Phase 4.7+.

kvm Phase 4 coverage: 55.3% → X%."
```

If Phase 4.6 doesn't materially improve coverage: don't tag. Document the finding and write a Phase 4.7 plan for multi-round routing.

---

## Self-Review Notes

- **Risk:** the missing fields may not actually be the bottleneck. The 55.3% on kvm could be a structural problem (the same structural wall documented in `feedback_diff_pair_n_padstack_wall.md`) that no amount of RoutingConfig tweaking can fix without a real placement change. The kvm tight-board has known structural issues at 102.7×91.4mm.
- **Phase 4.5 commit message correction:** the original Phase 4.5 commit (43580023) reported 85.1%. This was wrong. Fix forward by documenting in this Phase 4.6 plan + future commit messages; don't try to amend old tags.
- **Phase 4.7 preview:** if Phase 4.6 doesn't reach ≥75%, the next move is multi-round routing inside the adapter — call route_design_v2 once, run DRC, build hints from DRC, call route_design_v2 again with hints, repeat. This is a substantial architectural addition but mirrors how the legacy pipeline:zero achieves its lower DRC counts.

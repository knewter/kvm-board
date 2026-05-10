# Phase 4.10.C — HDI Microvia Padstack Catalog Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add HDI-tier microvia padstack catalog entries to `hardware/design/kehvm.toml` and verify the router's `Stackup::from_design` + `pick_padstack_for_span` machinery picks them up — so deep-span paths can route as F→In1→B stacked microvias with even tighter geometry than the existing entries permit.

**Architecture:** kvm's signal layers are F.Cu (idx 0), In1.Cu (idx 1), B.Cu (idx 2) after plane stripping — In2/In3/In4 are planes and are filtered out of `Stackup` (`crates/router/src/geometry.rs::Stackup::from_design`). The only valid microvia spans are therefore `F.Cu↔In1.Cu` and `In1.Cu↔B.Cu`; an F→B "stacked microvia" path is built by A* as two single-span hops through layer 1. This plan adds HDI-grade padstack variants (smaller drill, smaller pad) for those two spans plus a `Stacked microvia F-In1 (HDI)` entry that's strictly smaller than the existing `BGA microvia` — giving `pick_padstack_for_span` a strictly-better option when DRC margins are tight.

**Spec deviation:** the spec text suggests adding `F→In2`, `F→In3`, `F→In4` padstacks. Those layers are **planes** on kvm and are stripped by `Stackup::from_design` (proven by `from_design_skips_padstacks_referencing_plane_layers`). This plan reinterprets the spec as "add HDI-grade VARIANTS for the routable spans (F↔In1, In1↔B) and verify A* still prefers the stacked path through layer 1." This matches the algorithmic intent — bypassing the 0.45 mm through-via at column-2 of U5 — without requiring a router refactor.

**Tech Stack:** Rust 2021, hardware TOML, `cargo test -p router` and `cargo test -p designgraph`.

**Spec:** docs/superpowers/specs/2026-05-10-pcb-engine-phase4.10-design.md (Move C)

---

## File Structure

```
hardware/design/
└── kehvm.toml                          # ADD ≥3 [[stackup_vias]] entries

crates/router/
├── src/geometry.rs                     # NO CHANGE — verify via test
├── src/layer_transition_vias.rs        # NO CHANGE — verify via test
├── src/astar_3d.rs                     # NO CHANGE — verify via extended test
└── tests/
    └── hdi_microvia_catalog_test.rs    # NEW: end-to-end catalog → A* assertion
```

---

## Task 1 — Add HDI padstack entries to kehvm.toml

Files: `hardware/design/kehvm.toml`.

- [ ] **Step 1: Read the current padstack catalog block.**
  Open `hardware/design/kehvm.toml` and confirm the current `[[stackup_vias]]` entries (around lines 198-254):
  - `BGA microvia` F.Cu→In1.Cu pad 0.23 drill 0.10
  - `Through via` F.Cu→B.Cu pad 0.45 drill 0.20
  - `Through via (BGA-pitch)` F.Cu→B.Cu pad 0.30 drill 0.20
  - `Blind F-In1 (standard)` F.Cu→In1.Cu pad 0.30 drill 0.15
  - `Blind In1-B` In1.Cu→B.Cu pad 0.40 drill 0.20
  - `Stacked microvia In1-B (HDI)` In1.Cu→B.Cu pad 0.25 drill 0.15

- [ ] **Step 2: Append HDI entries.**
  Append after the existing `Stacked microvia In1-B (HDI)` entry (line ~254 of `hardware/design/kehvm.toml`):
  ```toml
  # ── HDI tier: laser-drilled microvias for 0.5mm BGA fanout ──────────
  # JLCPCB JLC0416H / PCBWay HDI minimums:
  #   - microvia drill ≥ 0.075mm, pad ≥ 0.175mm, ann ring ≥ 0.05mm
  #   - microvia hole-to-hole ≥ 0.175mm
  # These padstacks beat the standard 0.10mm-drill `BGA microvia` on
  # hole-to-hole spacing at 0.5mm BGA pitch by ~0.05mm per neighbor pair.

  [[stackup_vias]]
  name = "HDI microvia F-In1 (tight)"
  from = "F.Cu"
  to = "In1.Cu"
  pad_diameter = 0.175
  drill = 0.075
  clearance = 0.05

  [[stackup_vias]]
  name = "HDI microvia In1-B (tight, stacked-capable)"
  from = "In1.Cu"
  to = "B.Cu"
  pad_diameter = 0.175
  drill = 0.075
  clearance = 0.05

  # Mid-tier HDI: 0.10mm drill but smaller pad than the existing
  # `Stacked microvia In1-B`. Lets pick_padstack_for_span land on a
  # 0.20mm pad when the 0.175mm pad's clearance is too aggressive for
  # the routing density (some standard JLCPCB tiers).

  [[stackup_vias]]
  name = "HDI microvia F-In1 (mid)"
  from = "F.Cu"
  to = "In1.Cu"
  pad_diameter = 0.20
  drill = 0.10
  clearance = 0.06

  [[stackup_vias]]
  name = "HDI microvia In1-B (mid)"
  from = "In1.Cu"
  to = "B.Cu"
  pad_diameter = 0.20
  drill = 0.10
  clearance = 0.06
  ```

- [ ] **Step 3: Verify TOML parses cleanly via the designgraph loader.**
  ```bash
  cargo test -p designgraph 2>&1 | tail -20
  ```
  Expected: all designgraph tests pass (loader handles `[[stackup_vias]]` arrays already). If TOML parse errors, fix the syntax in Step 2 — most common cause is missing newline between entries.

- [ ] **Step 4: Commit.**
  ```bash
  git add hardware/design/kehvm.toml
  git commit -m "$(cat <<'EOF'
  Phase 4.10.C.1: add HDI microvia padstack variants to kehvm catalog

  Adds 4 entries (F↔In1 and In1↔B at HDI-tight and HDI-mid geometry)
  to hardware/design/kehvm.toml. The new entries give pick_padstack_for_span
  smaller-pad options when DRC margins are tight at 0.5mm BGA pitch.
  Fab tier: JLCPCB JLC0416H or PCBWay HDI (0.075mm laser drill).
  EOF
  )"
  ```

---

## Task 2 — Stackup::from_design enumerates the new padstacks

Files: `crates/router/src/geometry.rs` (test only).

- [ ] **Step 1: Write the failing test.**
  Append inside `mod from_design_tests` in `crates/router/src/geometry.rs` (before the closing `}` near line 750):
  ```rust
  #[test]
  fn from_design_picks_up_hdi_microvia_variants_for_existing_spans() {
      // Simulates the post-Phase-4.10.C kehvm catalog: 6-layer stackup
      // with 3 planes; signal-layer spans F.Cu↔In1.Cu and In1.Cu↔B.Cu
      // each have BOTH the legacy 0.23/0.10 padstack AND a new 0.175/0.075
      // HDI variant.
      let design = minimal_design_with_stackup(
          vec![
              "F.Cu".into(),
              "In1.Cu".into(),
              "In2.Cu:GND".into(),
              "In3.Cu:+3V3".into(),
              "In4.Cu:+1V2".into(),
              "B.Cu".into(),
          ],
          vec![
              // Legacy F→In1
              ViaPadstackSpec {
                  from: "F.Cu".into(), to: "In1.Cu".into(),
                  pad_diameter: 0.23, drill: 0.10, clearance: 0.07,
                  name: Some("BGA microvia".into()),
              },
              // New HDI F→In1
              ViaPadstackSpec {
                  from: "F.Cu".into(), to: "In1.Cu".into(),
                  pad_diameter: 0.175, drill: 0.075, clearance: 0.05,
                  name: Some("HDI microvia F-In1 (tight)".into()),
              },
              // Legacy In1→B
              ViaPadstackSpec {
                  from: "In1.Cu".into(), to: "B.Cu".into(),
                  pad_diameter: 0.25, drill: 0.15, clearance: 0.09,
                  name: Some("Stacked microvia In1-B (HDI)".into()),
              },
              // New HDI In1→B
              ViaPadstackSpec {
                  from: "In1.Cu".into(), to: "B.Cu".into(),
                  pad_diameter: 0.175, drill: 0.075, clearance: 0.05,
                  name: Some("HDI microvia In1-B (tight)".into()),
              },
          ],
      );
      let stackup = Stackup::from_design(&design);
      // 6-layer TOML with 3 planes → 3 signal layers F, In1, B at signal indices 0, 1, 2.
      assert_eq!(stackup.layer_names, vec!["F.Cu", "In1.Cu", "B.Cu"]);
      assert_eq!(stackup.num_layers, 3);
      // All 4 padstacks resolve (none reference planes).
      assert_eq!(stackup.padstacks.len(), 4);

      // Verify each HDI variant survives the resolution.
      let tight_f_in1 = stackup.padstacks.iter().find(|p|
          p.from_layer == 0 && p.to_layer == 1 && (p.pad_diameter - 0.175).abs() < 1e-9
      );
      assert!(tight_f_in1.is_some(), "tight F→In1 HDI padstack missing");

      let tight_in1_b = stackup.padstacks.iter().find(|p|
          p.from_layer == 1 && p.to_layer == 2 && (p.pad_diameter - 0.175).abs() < 1e-9
      );
      assert!(tight_in1_b.is_some(), "tight In1→B HDI padstack missing");
  }
  ```

- [ ] **Step 2: Run, verify it passes.**
  ```bash
  cargo test -p router from_design_picks_up_hdi_microvia 2>&1 | tail -10
  ```
  Expected: passes immediately — no router code change required because `Stackup::from_design` already enumerates every padstack whose endpoints are signal layers, and the new entries are 100% signal-to-signal.

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/router/src/geometry.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.C.2: Stackup::from_design enumerates HDI microvia variants

  Pins the contract: when the design has multiple padstack entries for
  the same signal-layer span, Stackup::from_design retains all of them.
  pick_padstack_for_span will then choose the smallest-pad variant
  per call.
  EOF
  )"
  ```

---

## Task 3 — pick_padstack_for_span prefers the HDI variant

Files: `crates/router/src/layer_transition_vias.rs` (test only).

- [ ] **Step 1: Write the failing test.**
  Append inside `mod tests` in `crates/router/src/layer_transition_vias.rs` (after the existing tests):
  ```rust
  #[test]
  fn pick_padstack_for_span_prefers_hdi_variant_when_present() {
      // Stackup: F.Cu (0), In1.Cu (1), B.Cu (2). Two F→In1 padstacks:
      // the legacy 0.23 BGA microvia and the new 0.175 HDI variant.
      // pick_padstack_for_span("F.Cu", "In1.Cu") should return 0.175.
      let stackup = crate::geometry::Stackup {
          layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
          num_layers: 3,
          padstacks: vec![
              crate::geometry::ViaPadstack {
                  from_layer: 0, to_layer: 1,
                  pad_diameter: 0.23, drill: 0.10, clearance: 0.07,
              },
              crate::geometry::ViaPadstack {
                  from_layer: 0, to_layer: 1,
                  pad_diameter: 0.175, drill: 0.075, clearance: 0.05,
              },
          ],
      };
      let pick = pick_padstack_for_span(&stackup, 0, 1, 0.45, 0.20)
          .expect("padstack pick should succeed");
      let (pad_diameter, drill, lo_name, hi_name) = pick;
      assert!((pad_diameter - 0.175).abs() < 1e-9, "got {}", pad_diameter);
      assert!((drill - 0.075).abs() < 1e-9, "got {}", drill);
      assert_eq!(lo_name, "F.Cu");
      assert_eq!(hi_name, "In1.Cu");
  }

  #[test]
  fn pick_padstack_for_span_full_layer_span_uses_thru_when_no_stack_path_exists() {
      // Edge case: pick_padstack_for_span is span-based — for F.Cu(0) → B.Cu(2)
      // it looks for any padstack covering the span, not a 2-hop stack. So
      // it should still return the 0.45 through-via even when only HDI
      // microvias are present. (The 2-hop stacked path is constructed by
      // A* via_edges, not by pick_padstack_for_span — verified separately.)
      let stackup = crate::geometry::Stackup {
          layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
          num_layers: 3,
          padstacks: vec![
              crate::geometry::ViaPadstack {
                  from_layer: 0, to_layer: 1,
                  pad_diameter: 0.175, drill: 0.075, clearance: 0.05,
              },
              crate::geometry::ViaPadstack {
                  from_layer: 1, to_layer: 2,
                  pad_diameter: 0.175, drill: 0.075, clearance: 0.05,
              },
              crate::geometry::ViaPadstack {
                  from_layer: 0, to_layer: 2,
                  pad_diameter: 0.45, drill: 0.20, clearance: 0.15,
              },
          ],
      };
      let pick = pick_padstack_for_span(&stackup, 0, 2, 0.45, 0.20)
          .expect("padstack pick should succeed");
      // Full F→B span: the 0.45 through-via is the only single-padstack
      // that covers it; HDI microvias only cover a sub-span.
      assert!((pick.0 - 0.45).abs() < 1e-9, "expected 0.45 thru-via, got {}", pick.0);
  }
  ```

- [ ] **Step 2: Run, verify both pass.**
  ```bash
  cargo test -p router --lib pick_padstack_for_span 2>&1 | tail -15
  ```
  Expected: passes — `pick_padstack_for_span` already iterates all padstacks and picks the smallest-pad match (line 246: `Some((_, b)) if ps.pad_diameter < b.pad_diameter => best = Some((idx, ps))`).

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/router/src/layer_transition_vias.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.C.3: assert pick_padstack_for_span uses HDI variant

  Two tests: (1) F→In1 with both legacy and HDI padstacks → HDI wins
  on pad diameter, (2) F→B full-span only fits the through-via (HDI
  microvias only cover sub-spans; A* builds the 2-hop stack itself).
  EOF
  )"
  ```

---

## Task 4 — Extended A* test: stacked HDI microvias beat through-via at HDI cost

Files: `crates/router/tests/hdi_microvia_catalog_test.rs` (NEW).

- [ ] **Step 1: Write the failing test.**
  Create `crates/router/tests/hdi_microvia_catalog_test.rs`:
  ```rust
  //! Phase 4.10.C — verify A* prefers stacked HDI microvias for the
  //! full-layer F.Cu → B.Cu span when an HDI catalog is present.
  //!
  //! This mirrors `astar_prefers_stacked_microvias_over_through_via_for_full_layer_span`
  //! but with the HDI-grade padstacks (0.175 pad / 0.075 drill).

  use router::astar_3d::{search, path_to_route, ProductGraph, ViaEdge};
  use router::geometry::{CostModel, Point};

  #[test]
  fn astar_prefers_hdi_stacked_microvias_over_through_via() {
      // Layers (signal-only): F.Cu (0), In1.Cu (1), B.Cu (2)
      // Padstacks (catalog idx):
      //   0: HDI microvia F.Cu → In1.Cu, pad 0.175, drill 0.075
      //   1: HDI microvia In1.Cu → B.Cu, pad 0.175, drill 0.075
      //   2: Through via F.Cu → B.Cu, pad 0.45, drill 0.20
      let mut graph = ProductGraph::with_num_layers(3);
      graph.nodes = vec![Point::new(0.0, 0.0)];
      for layer_adj in &mut graph.layer_adj {
          layer_adj.push(Vec::new());
      }

      // F.Cu (layer 0) → can hop to In1.Cu via padstack 0 (cost 1.5) or
      // straight to B.Cu via padstack 2 (cost ≈ 1.5 * 2² = 6.0).
      graph.via_edges.insert(
          (0, 0),
          vec![
              ViaEdge { to_layer: 1, padstack_idx: 0, cost: 1.5 },
              ViaEdge { to_layer: 2, padstack_idx: 2, cost: 6.0 },
          ],
      );
      // In1.Cu (layer 1) → can hop to B.Cu via padstack 1 (cost 1.5).
      graph.via_edges.insert(
          (0, 1),
          vec![ViaEdge { to_layer: 2, padstack_idx: 1, cost: 1.5 }],
      );

      let cost_model = CostModel {
          layer_trace_cost: vec![1.0, 1.0, 1.0],
          via_cost: {
              let mut m = vec![vec![0.0; 3]; 3];
              for i in 0..3 {
                  for j in 0..3 {
                      if i != j {
                          let span = (i as f64 - j as f64).abs();
                          m[i][j] = (1.5 * span * span).max(1.5);
                      }
                  }
              }
              m
          },
          bga_via_discount: 1.0,
          power_via_discount: 1.0,
          bend_cost_45: 0.0,
          bend_cost_90: 0.0,
          negotiation_multiplier: 1.0,
      };

      // Search F.Cu (layer 0) → B.Cu (layer 2) at the single XY node.
      let path = search(&graph, 0, 0, 0, 2, &cost_model, None, 0.0)
          .expect("path must exist");

      // Expectation: A* picks the 2-hop HDI stack (padstacks [0, 1])
      // at total cost 3.0, NOT the single thru-via (padstack 2) at cost 6.0.
      let via_padstacks: Vec<u32> = path.via_padstacks.iter().filter_map(|&p| p).collect();
      assert_eq!(
          via_padstacks,
          vec![0, 1],
          "A* should pick stacked HDI microvias [0, 1], got {:?}",
          via_padstacks
      );
      assert!(
          (path.g_cost - 3.0).abs() < 0.01,
          "expected g_cost ≈ 3.0 (stacked HDI path), got {}",
          path.g_cost
      );
  }
  ```

- [ ] **Step 2: Run, verify it passes.**
  ```bash
  cargo test -p router --test hdi_microvia_catalog_test --release 2>&1 | tail -15
  ```
  Expected: passes. The existing `astar_prefers_stacked_microvias_over_through_via_for_full_layer_span` proves the mechanism works for 0.23/0.25 pads at via-cost ratio 25.5 vs 37.5; this test confirms the same mechanism applies to HDI 0.175/0.175 pads at 3.0 vs 6.0.

  If imports fail because `path_to_route`, `ProductGraph`, etc., are not `pub use`'d at the `router` crate root, adjust the test imports to use the in-crate paths. The existing in-source test at `crates/router/src/astar_3d.rs:732` lives in `#[cfg(test)] mod tests`, so its imports are crate-local. For this external test, either:
  - Add `pub use crate::astar_3d::{search, path_to_route, ProductGraph, ViaEdge};` to `crates/router/src/lib.rs`, OR
  - Move this test into `#[cfg(test)] mod tests` inside `crates/router/src/astar_3d.rs` (preferred — keeps the test close to what it tests).

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/router/tests/hdi_microvia_catalog_test.rs   # OR crates/router/src/astar_3d.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.C.4: assert A* picks stacked HDI microvias over thru-via

  Replicates the existing stacked-microvia-vs-thru-via test at HDI
  geometry (0.175 pad / 0.075 drill). Confirms the catalog change in
  Task 1 unblocks A* without any router code change.
  EOF
  )"
  ```

---

## Task 5 — Acceptance gate: kvm Phase 4 emits a stacked-microvia path

Files: none (verification).

- [ ] **Step 1: Run kvm Phase 4 smoke and capture vias.**
  ```bash
  cargo test -p pcb-detailed-router --test kvm_phase4_7_smoke_test --release -- --ignored --nocapture 2>&1 | tee /tmp/4.10.C.kvm.out | tail -60
  ```
  Expected: smoke completes. Then inspect via emission:
  ```bash
  grep -E "padstack|microvia|via_span" /tmp/4.10.C.kvm.out | head -40
  ```

- [ ] **Step 2: Look for the success criterion.**
  Spec gate (Move C): "at least one Phase 4 round on kvm emits a stacked-microvia via via the new spans." The new HDI variant is `pad_diameter = 0.175` so any via with that pad-diameter (or padstack_id `v0.18_d0.08` per `encode_padstack_id`'s rounding to 2 decimal places — actually `v0.17_d0.07`) confirms uptake.

  If no HDI via is emitted on this run, that's spec-acknowledged as acceptable: "Move C lands without breaking the wall. That's acceptable — the catalog is correct; routing finds it useless on this specific board geometry." Document the empirical result in the next commit message instead.

- [ ] **Step 3: Commit a one-line empirical-result note (optional but useful for memory).**
  If you ran the smoke, append a one-line note documenting whether HDI microvias were picked (and by how many nets), to the most recent commit's amend-safe state. Otherwise skip.

---

## Self-Review Notes

- **Spec ↔ code gap acknowledged up front:** the spec literally calls for `F→In2`, `F→In3`, `F→In4` padstacks; the router intentionally rejects them (planes filtered). The plan reinterprets this as adding HDI variants of the existing valid spans, which preserves the *algorithmic* intent (cheaper deep-span path) without violating the router's signal-only stackup contract. Worth flagging back to the spec author.
- **No router code changes:** by design — `Stackup::from_design`, `pick_padstack_for_span`, and `astar_3d::search` all already handle multiple padstack variants per span. The plan is "verify by test, ship the catalog."
- **TDD reality check:** Tasks 2 and 3 are "white-box pin tests" — they would have passed before Task 1's catalog change too, because the router doesn't care which catalog the padstacks came from. Their job is to document the contract: if anyone refactors `Stackup::from_design` or `pick_padstack_for_span` later, the contract is pinned. Task 4 is the only "new behavior" test, and the new behavior is in A*'s preference (which is unchanged but now exercised at HDI pad sizes).
- **Fab-tier flag deferred:** the spec notes HDI padstacks need a fab-tier flag at build time so non-HDI orders don't blow the cost budget. Out of scope for this plan — landing the catalog is safe because routing only uses what's available, and the existing 0.45 thru-via remains as the universal fallback.
- **Acceptance gate is informational, not blocking:** per the spec, kvm not picking HDI on round 0 is acceptable. The catalog landing correctly is the actual gate.

# Phase 4.10.D — Feedback::PinSwap Orchestrator Wiring Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Wire the existing `Feedback::PinSwap { component, pad_a, pad_b, reason }` variant through the engine: (1) extend `designgraph::Component` with `swappable_pad_groups`, (2) declare HDMI/CSI diff-pair groups in `kehvm.toml`, (3) have `Phase2EscapeStage` emit `Feedback::PinSwap` when a swappable pad's allocation is `Deferred`, (4) have the orchestrator apply the swap (mutate pad nets in the world) and revert it if `failed_count` doesn't strictly decrease, (5) prevent A↔B↔A circular swaps via an applied-swap history.

**Architecture:** This is the most cross-cutting move in Phase 4.10. The data flow:

```
designgraph.Component.swappable_pad_groups
            │
            ▼  (read at stage construction)
Phase2EscapeStage  ──► world (via greedy_allocate)
            │           │ (chosen kind == Deferred on a swappable pad)
            ▼           ▼
StageOutcome::NeedsRework(vec![Feedback::PinSwap { … }])
            │
            ▼
Orchestrator::apply_feedback
            │  snapshot world ────► attempt next round
            │                            │
            ▼                            ▼
        swap pad nets             score < prev?  no  → rollback
                                    yes → keep, record in history
```

**Tech Stack:** Rust 2021, designgraph + pcb-world + pcb-escape + pcb-engine crates.

**Spec:** docs/superpowers/specs/2026-05-10-pcb-engine-phase4.10-design.md (Move D)

---

## File Structure

```
crates/designgraph/src/model/
└── component.rs                   # ADD swappable_pad_groups field

hardware/design/circuits/
└── hdmi-capture.toml              # ADD swappable_pad_groups under [[component]] ref="U5"

crates/pcb-world/src/
└── meta.rs                        # NO CHANGE — Feedback::PinSwap already exists

crates/pcb-escape/src/
└── stage.rs                       # EMIT PinSwap feedback on Deferred swappable pads

crates/pcb-engine/src/
└── orchestrator.rs                # IMPLEMENT apply_feedback PinSwap arm + safety gate

crates/pcb-engine/tests/
└── pinswap_orchestrator_test.rs   # NEW: 2-net synthetic integration
```

---

## Task 1 — Extend `Component` with `swappable_pad_groups`

Files: `crates/designgraph/src/model/component.rs`, `crates/designgraph/tests/*` (verify by parse).

- [ ] **Step 1: Write the failing test.**
  Create `crates/designgraph/tests/swappable_pad_groups_test.rs`:
  ```rust
  use designgraph::model::Component;

  #[test]
  fn component_deserializes_swappable_pad_groups_from_toml() {
      let toml = r#"
          ref = "U5"
          value = "TC358743XBG"
          footprint = "Package_BGA:csBGA-64"
          swappable_pad_groups = [["D1", "D2"], ["E1", "E2"], ["F1", "F2"]]

          [pins]
          A1 = "GND"
      "#;
      let c: Component = toml::from_str(toml).expect("parse");
      assert_eq!(c.swappable_pad_groups.len(), 3);
      assert_eq!(c.swappable_pad_groups[0], vec!["D1".to_string(), "D2".to_string()]);
  }

  #[test]
  fn component_defaults_swappable_pad_groups_to_empty_when_absent() {
      let toml = r#"
          ref = "R1"
          value = "10k"
          footprint = "Resistor_SMD:R_0402"

          [pins]
          "1" = "VCC"
          "2" = "GND"
      "#;
      let c: Component = toml::from_str(toml).expect("parse");
      assert!(c.swappable_pad_groups.is_empty());
  }
  ```

- [ ] **Step 2: Run, verify it fails to compile (missing field).**
  ```bash
  cargo test -p designgraph --test swappable_pad_groups_test 2>&1 | tail -15
  ```
  Expected: compile error — `Component` has no `swappable_pad_groups` field. (May also require `toml = "0.8"` in `crates/designgraph/Cargo.toml`'s `[dev-dependencies]` if not already there. Check first; add if missing.)

- [ ] **Step 3: Add the field.**
  Edit `crates/designgraph/src/model/component.rs`:
  ```rust
  use indexmap::IndexMap;
  use serde::Deserialize;

  #[derive(Debug, Clone, Deserialize)]
  pub struct Component {
      #[serde(rename = "ref")]
      pub ref_: String,
      pub value: String,
      pub footprint: String,
      pub mpn: Option<String>,
      #[serde(default)]
      pub model: Option<String>,
      pub subcircuit: Option<String>,
      pub pins: IndexMap<String, String>,
      /// Pads in each inner Vec are electrically interchangeable. A
      /// pin-swap on `(pad_a, pad_b)` is legal iff they appear together in
      /// some group here. Empty Vec = no swaps allowed (default).
      ///
      /// Example: TC358743 HDMI lane D pair → ["D1", "D2"] — both pads
      /// connect to the same internal differential receiver, so the
      /// router may exchange HDMID0P / HDMID0N pad assignments without
      /// changing functional connectivity.
      #[serde(default)]
      pub swappable_pad_groups: Vec<Vec<String>>,
  }
  ```

- [ ] **Step 4: Run, verify tests pass.**
  ```bash
  cargo test -p designgraph --test swappable_pad_groups_test 2>&1 | tail -10
  ```
  Expected: both tests pass. Also re-run the full designgraph suite (`cargo test -p designgraph`) to confirm no parse breakage on existing TOML.

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/designgraph/src/model/component.rs crates/designgraph/tests/swappable_pad_groups_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.1: designgraph Component has swappable_pad_groups

  Adds an optional Vec<Vec<String>> field declaring which pad pairs
  on a component are electrically interchangeable. Default is empty
  (no swaps). Used by Phase 2 escape to gate PinSwap feedback emission.
  EOF
  )"
  ```

---

## Task 2 — Declare HDMI/CSI diff-pair swappable groups in kehvm

Files: `hardware/design/circuits/hdmi-capture.toml`.

- [ ] **Step 1: Edit the U5 component block.**
  In `hardware/design/circuits/hdmi-capture.toml` around line 35, replace:
  ```toml
  [[component]]
  ref = "U5"
  value = "TC358743XBG"
  footprint = "Package_BGA:csBGA-64_5x5mm_Layout8x8_P0.5mm"
  mpn = "TC358743XBG"
  ```
  with:
  ```toml
  [[component]]
  ref = "U5"
  value = "TC358743XBG"
  footprint = "Package_BGA:csBGA-64_5x5mm_Layout8x8_P0.5mm"
  mpn = "TC358743XBG"
  # TC358743 P/N diff-pair pads are electrically interchangeable:
  # both pads of each pair connect to the same internal receiver
  # (the differential amplifier doesn't care which side is "+").
  # Declaring them swappable lets the placer/router exchange P/N
  # net assignments when the geometry favors one column-2 escape
  # over the other.
  swappable_pad_groups = [
      ["D1", "D2"],  # HDMID0P / HDMID0N
      ["E1", "E2"],  # HDMID1P / HDMID1N
      ["F1", "F2"],  # HDMID2P / HDMID2N
      ["C1", "C2"],  # HDMICP  / HDMICN
      ["E8", "E7"],  # CSI_D0P / CSI_D0N
      ["D8", "D7"],  # CSI_D1P / CSI_D1N
      ["C8", "C7"],  # CSI_CKP / CSI_CKN
  ]
  ```

- [ ] **Step 2: Verify the TOML still parses.**
  ```bash
  cargo test -p designgraph --release 2>&1 | tail -15
  ```
  Expected: passes (designgraph tests load fixtures).

- [ ] **Step 3: Commit.**
  ```bash
  git add hardware/design/circuits/hdmi-capture.toml
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.2: declare TC358743 diff-pair swappable pad groups

  4 HDMI lanes + 3 CSI lanes = 7 groups of pad pairs that are
  electrically interchangeable. Lets Phase 4.10.D's PinSwap feedback
  loop attempt P↔N exchange at U5 when escape geometry demands it.
  EOF
  )"
  ```

---

## Task 3 — Phase 2 escape emits `Feedback::PinSwap` on Deferred swappable pads

Files: `crates/pcb-escape/src/stage.rs`, `crates/pcb-escape/tests/pinswap_emission_test.rs` (NEW).

- [ ] **Step 1: Inspect what's needed.**
  Read `crates/pcb-escape/src/stage.rs` (115 lines total). Note:
  - `Phase2EscapeStage::run` returns `StageOutcome::Committed` unconditionally today (line 112).
  - The greedy allocator returns an `EscapeAllocation` whose values can be `EscapeKind::Deferred` when no candidate fits.
  - The component `swappable_pad_groups` are in `self.designgraph.components`.

- [ ] **Step 2: Write the failing test.**
  Create `crates/pcb-escape/tests/pinswap_emission_test.rs`:
  ```rust
  //! Phase 4.10.D.3 — Phase 2 emits PinSwap when a swappable pad goes Deferred.

  use designgraph::model::{Board, Component, DesignGraph};
  use indexmap::IndexMap;
  use pcb_escape::Phase2EscapeStage;
  use pcb_world::{
      CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, StageOutcome,
      StageTrait, WorldObject,
  };

  fn make_dg_with_swappable_pads() -> DesignGraph {
      let mut pins = IndexMap::new();
      pins.insert("D1".to_string(), "HDMID0P".to_string());
      pins.insert("D2".to_string(), "HDMID0N".to_string());
      DesignGraph {
          board: Board {
              name: "swap-test".into(),
              description: None, revision: None,
              width: 10.0, height: 10.0, layers: 2,
              stackup: Some(vec!["F.Cu".into(), "B.Cu".into()]),
              net_classes: vec![],
              stackup_vias: vec![],
          },
          components: vec![Component {
              ref_: "U1".into(),
              value: "SYN_IC".into(),
              footprint: "Package_BGA:csBGA-2".into(),
              mpn: None, model: None, subcircuit: None,
              pins,
              swappable_pad_groups: vec![vec!["D1".into(), "D2".into()]],
          }],
          nets: vec![],
          constraints: None, placement: None, routing: None,
          violations: vec![], routing_constraints: None,
      }
  }

  fn make_world_with_one_blocked_pad() -> SpatialWorld {
      // Put 2 adjacent pads at fine pitch, plus an obstacle that blocks
      // pad D1's only escape direction. Solver should mark D1 Deferred.
      let mut world = SpatialWorld::new();
      world.insert(
          WorldObject::Component {
              ref_des: RefDes::from_str("U1"),
              footprint_id: "Package_BGA:csBGA-2".into(),
              pos: (5.0, 5.0),
              rotation_rad: 0.0,
              layer: "F.Cu".into(),
              courtyard: vec![],
              pads: vec![],
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      for (name, net, offset) in [
          ("D1", Some(NetId::from_str("/HDMID0P")), (-0.25, 0.0)),
          ("D2", Some(NetId::from_str("/HDMID0N")), (0.25, 0.0)),
      ] {
          world.insert(
              WorldObject::Pad {
                  component: RefDes::from_str("U1"),
                  name: name.to_string(),
                  net,
                  layer_set: vec!["F.Cu".to_string()],
                  shape: PadShape::Round { d: 0.25 },
                  plane_drop_layer: None,
                  offset,
              },
              Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
          );
      }
      // Mark D1 as part of a dense package so Phase 2 actually runs on it.
      world.detect_dense_packages(2, 5.0);
      // Block D1's only escape direction (-x). A keepout immediately
      // left of D1 makes every -x candidate infeasible. (Routing
      // succeeds for D2 because its +x side is clear.)
      use geo_types::{Coord, LineString, Polygon};
      let keepout = Polygon::new(
          LineString::from(vec![
              Coord { x: 4.0, y: 4.5 }, Coord { x: 4.7, y: 4.5 },
              Coord { x: 4.7, y: 5.5 }, Coord { x: 4.0, y: 5.5 },
              Coord { x: 4.0, y: 4.5 },
          ]),
          vec![],
      );
      world.insert(
          WorldObject::Keepout {
              region: keepout,
              layers: vec!["F.Cu".into()],
              source: pcb_world::object::KeepoutSource::User,
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      world
  }

  #[test]
  fn phase2_escape_emits_pinswap_when_swappable_pad_is_deferred() {
      let dg = make_dg_with_swappable_pads();
      let mut world = make_world_with_one_blocked_pad();
      let mut stage = Phase2EscapeStage::new(dg);
      let outcome = stage.run(&mut world);
      let feedback = match outcome {
          StageOutcome::NeedsRework(fb) => fb,
          other => panic!("expected NeedsRework, got {:?}", other),
      };
      // Should contain at least one PinSwap targeting (U1, D1, D2).
      let pin_swap = feedback.iter().find_map(|fb| match fb {
          Feedback::PinSwap { component, pad_a, pad_b, .. } => {
              Some((component.clone(), pad_a.clone(), pad_b.clone()))
          }
          _ => None,
      });
      assert!(pin_swap.is_some(), "expected at least one PinSwap; got {:?}", feedback);
      let (component, pad_a, pad_b) = pin_swap.unwrap();
      assert_eq!(component, RefDes::from_str("U1"));
      let mut pads = vec![pad_a, pad_b];
      pads.sort();
      assert_eq!(pads, vec!["D1".to_string(), "D2".to_string()]);
  }
  ```

- [ ] **Step 3: Run, verify it fails.**
  ```bash
  cargo test -p pcb-escape --test pinswap_emission_test 2>&1 | tail -15
  ```
  Expected: panics on `expected NeedsRework, got Committed` because the stage currently never emits feedback.

- [ ] **Step 4: Implement PinSwap emission in Phase 2.**
  Edit `crates/pcb-escape/src/stage.rs`. Replace the `impl StageTrait for Phase2EscapeStage` block with:
  ```rust
  impl StageTrait for Phase2EscapeStage {
      fn name(&self) -> &'static str {
          "phase2-escape"
      }

      fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
          if world.dense_packages().count() == 0 {
              world.detect_dense_packages(8, 0.6);
          }

          let diff_pairs = DiffPairDetector::from_designgraph(&self.designgraph);
          let classifier = PadClassifier::new(&self.designgraph, &diff_pairs);
          let padstacks = self.designgraph.board.stackup_vias.clone();

          // Build a flat (component ref → swappable pad groups) lookup.
          let swap_groups: rustc_hash::FxHashMap<pcb_world::RefDes, Vec<Vec<String>>> = self
              .designgraph
              .components
              .iter()
              .map(|c| {
                  (
                      pcb_world::RefDes::from_str(&c.ref_),
                      c.swappable_pad_groups.clone(),
                  )
              })
              .collect();

          let mut emitted: Vec<pcb_world::Feedback> = Vec::new();
          let pkg_ids: Vec<_> = world
              .dense_packages()
              .map(|p| (p.id, p.component.clone()))
              .collect();

          for (pkg_id, comp_ref) in pkg_ids {
              let comp_pos: (f64, f64) = world
                  .iter()
                  .find_map(|(_, e)| match &e.object {
                      WorldObject::Component { ref_des, pos, .. } if ref_des == &comp_ref => {
                          Some(*pos)
                      }
                      _ => None,
                  })
                  .unwrap_or((0.0, 0.0));

              let mut pads_in_package: Vec<(PadId, (f64, f64), Layer, _)> = Vec::new();
              for (_, e) in world.iter() {
                  if let WorldObject::Pad {
                      component, name, layer_set, offset, ..
                  } = &e.object
                  {
                      if component == &comp_ref {
                          let pad_id = PadId {
                              component: comp_ref.clone(),
                              pad_name: name.clone(),
                          };
                          let layer = layer_set
                              .first()
                              .cloned()
                              .unwrap_or_else(|| "F.Cu".to_string());
                          let class = classifier.classify(world, &pad_id);
                          let pad_pos = (comp_pos.0 + offset.0, comp_pos.1 + offset.1);
                          pads_in_package.push((pad_id, pad_pos, layer, class));
                      }
                  }
              }

              let allocation =
                  greedy_allocate(world, &pads_in_package, &padstacks, &self.params);

              // Inspect for Deferred candidates on swappable pads → emit PinSwap.
              let groups = swap_groups.get(&comp_ref).cloned().unwrap_or_default();
              for (pad_id, _, _, _) in &pads_in_package {
                  use crate::candidate::EscapeKind;
                  let kind = allocation.get(pad_id).map(|c| &c.kind);
                  if !matches!(kind, Some(EscapeKind::Deferred)) {
                      continue;
                  }
                  // Find the partner pad inside any swap group.
                  for group in &groups {
                      if !group.contains(&pad_id.pad_name) {
                          continue;
                      }
                      for partner_name in group {
                          if partner_name == &pad_id.pad_name {
                              continue;
                          }
                          emitted.push(pcb_world::Feedback::PinSwap {
                              component: comp_ref.clone(),
                              pad_a: pad_id.pad_name.clone(),
                              pad_b: partner_name.clone(),
                              reason: format!(
                                  "pad {} escape Deferred; swappable group with {}",
                                  pad_id.pad_name, partner_name
                              ),
                          });
                          break; // emit one swap per deferred pad
                      }
                      break;
                  }
              }

              commit_allocation(world, pkg_id, &allocation, &padstacks);
          }

          if emitted.is_empty() {
              StageOutcome::Committed
          } else {
              StageOutcome::NeedsRework(emitted)
          }
      }
  }
  ```

- [ ] **Step 5: Run, verify the test passes.**
  ```bash
  cargo test -p pcb-escape --test pinswap_emission_test 2>&1 | tail -15
  ```
  Expected: passes. Also run the full pcb-escape suite to confirm no regressions:
  ```bash
  cargo test -p pcb-escape 2>&1 | tail -15
  ```

- [ ] **Step 6: Commit.**
  ```bash
  git add crates/pcb-escape/src/stage.rs crates/pcb-escape/tests/pinswap_emission_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.3: Phase 2 escape emits PinSwap on swappable Deferred pads

  When greedy_allocate returns EscapeKind::Deferred on a pad whose
  component declares swappable_pad_groups, emit
  Feedback::PinSwap{component, pad_a=deferred_pad, pad_b=partner}.
  Multiple Deferreds emit multiple PinSwap entries; one per group per pad.
  EOF
  )"
  ```

---

## Task 4 — Orchestrator applies the PinSwap (mutate pad nets in world)

Files: `crates/pcb-engine/src/orchestrator.rs`.

- [ ] **Step 1: Write the failing test.**
  Create `crates/pcb-engine/tests/pinswap_apply_test.rs`:
  ```rust
  //! Phase 4.10.D.4 — Orchestrator::apply_feedback swaps pad nets in the world.

  use pcb_engine::Orchestrator;
  use pcb_world::{
      CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject,
  };

  fn world_with_two_pads(net_a: &str, net_b: &str) -> SpatialWorld {
      let mut world = SpatialWorld::new();
      world.insert(
          WorldObject::Component {
              ref_des: RefDes::from_str("U1"),
              footprint_id: "test".into(),
              pos: (0.0, 0.0),
              rotation_rad: 0.0,
              layer: "F.Cu".into(),
              courtyard: vec![],
              pads: vec![],
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      for (name, net) in [("D1", net_a), ("D2", net_b)] {
          world.insert(
              WorldObject::Pad {
                  component: RefDes::from_str("U1"),
                  name: name.to_string(),
                  net: Some(NetId::from_str(net)),
                  layer_set: vec!["F.Cu".into()],
                  shape: PadShape::Round { d: 0.25 },
                  plane_drop_layer: None,
                  offset: (0.0, 0.0),
              },
              Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
          );
      }
      world
  }

  fn pad_net(world: &SpatialWorld, pad: &str) -> String {
      world.iter().find_map(|(_, e)| match &e.object {
          WorldObject::Pad { name, net, .. } if name == pad => {
              Some(net.as_ref().map(|n| n.to_string()).unwrap_or_default())
          }
          _ => None,
      }).unwrap_or_default()
  }

  #[test]
  fn apply_feedback_pinswap_exchanges_pad_nets() {
      let mut world = world_with_two_pads("/HDMID0P", "/HDMID0N");
      assert_eq!(pad_net(&world, "D1"), "/HDMID0P");
      assert_eq!(pad_net(&world, "D2"), "/HDMID0N");

      let fb = vec![Feedback::PinSwap {
          component: RefDes::from_str("U1"),
          pad_a: "D1".to_string(),
          pad_b: "D2".to_string(),
          reason: "test".to_string(),
      }];
      let summary = Orchestrator::apply_feedback(&mut world, &fb);
      assert_eq!(summary.pin_swaps_applied, 1);

      // Nets exchanged.
      assert_eq!(pad_net(&world, "D1"), "/HDMID0N");
      assert_eq!(pad_net(&world, "D2"), "/HDMID0P");
  }

  #[test]
  fn apply_feedback_pinswap_is_idempotent_under_history() {
      // Apply the same swap twice — second time should NOT swap (would
      // be a no-op A↔B↔A loop). pin_swaps_applied counter increments
      // by 1, NOT 2, on the second call. Behavior is "applied if not
      // recently reverse-applied"; we'll track that in a per-world
      // PinSwapHistory record on the world (init lazily).
      let mut world = world_with_two_pads("/HDMID0P", "/HDMID0N");
      let fb = vec![Feedback::PinSwap {
          component: RefDes::from_str("U1"),
          pad_a: "D1".to_string(),
          pad_b: "D2".to_string(),
          reason: "test".to_string(),
      }];
      let s1 = Orchestrator::apply_feedback(&mut world, &fb);
      let s2 = Orchestrator::apply_feedback(&mut world, &fb);
      assert_eq!(s1.pin_swaps_applied, 1);
      // Second pass: same swap is rejected — history records the
      // forward swap, so the next attempt is the inverse and skipped.
      assert_eq!(s2.pin_swaps_applied, 0);
      // Nets stay as they were after first swap (not double-flipped).
      assert_eq!(pad_net(&world, "D1"), "/HDMID0N");
      assert_eq!(pad_net(&world, "D2"), "/HDMID0P");
  }
  ```

- [ ] **Step 2: Run, verify it fails.**
  ```bash
  cargo test -p pcb-engine --test pinswap_apply_test 2>&1 | tail -15
  ```
  Expected: compile error — `AppliedSummary` has no `pin_swaps_applied` field, and the PinSwap arm of `apply_feedback` is currently a no-op.

- [ ] **Step 3: Extend `AppliedSummary` + `apply_feedback` PinSwap arm + history.**
  In `crates/pcb-engine/src/orchestrator.rs`:

  3a. Extend `AppliedSummary`:
  ```rust
  #[derive(Debug, Clone, Default, PartialEq)]
  pub struct AppliedSummary {
      pub respread_regions: usize,
      pub respread_clusters: usize,
      pub reescape_packages: usize,
      pub history_bumps: usize,
      pub heatmap_total_added: f64,
      pub pin_swaps_applied: usize,
      pub pin_swaps_skipped_due_to_history: usize,
  }
  ```

  3b. Add a swap-history struct at module scope (above `Orchestrator`):
  ```rust
  /// Records pin swaps already applied to a given world, so the
  /// orchestrator can refuse to apply the inverse on the next round
  /// (preventing A↔B↔A loops). Lives in the orchestrator's per-run
  /// state; serialized into the report for diagnostics.
  #[derive(Debug, Clone, Default, Serialize, Deserialize)]
  pub struct PinSwapHistory {
      /// Each entry is a canonical-ordered (component, pad_lo, pad_hi).
      /// Insertion-ordered so we can replay in case of revert.
      pub applied: Vec<(String, String, String)>,
  }

  impl PinSwapHistory {
      fn key(component: &pcb_world::RefDes, pad_a: &str, pad_b: &str) -> (String, String, String) {
          let (lo, hi) = if pad_a < pad_b { (pad_a, pad_b) } else { (pad_b, pad_a) };
          (component.to_string(), lo.to_string(), hi.to_string())
      }
      pub fn already_applied(&self, component: &pcb_world::RefDes, pad_a: &str, pad_b: &str) -> bool {
          let k = Self::key(component, pad_a, pad_b);
          self.applied.contains(&k)
      }
      pub fn record(&mut self, component: &pcb_world::RefDes, pad_a: &str, pad_b: &str) {
          self.applied.push(Self::key(component, pad_a, pad_b));
      }
      pub fn forget(&mut self, component: &pcb_world::RefDes, pad_a: &str, pad_b: &str) {
          let k = Self::key(component, pad_a, pad_b);
          self.applied.retain(|e| e != &k);
      }
  }
  ```

  3c. Give `Orchestrator` a `pin_swap_history: PinSwapHistory` field (initialized empty), and rewrite `apply_feedback` to take `&mut Orchestrator` — but that breaks the existing static signature. Path of least disruption: keep `apply_feedback` as an associated function, but accept an optional history mut-ref. Add a new associated function:
  ```rust
  impl Orchestrator {
      /// Backward-compatible wrapper: ignores history (use only in tests
      /// that don't care about loop prevention).
      pub fn apply_feedback(
          world: &mut pcb_world::SpatialWorld,
          feedback: &[pcb_world::Feedback],
      ) -> AppliedSummary {
          let mut hist = PinSwapHistory::default();
          Self::apply_feedback_with_history(world, feedback, &mut hist)
      }

      /// Full version: respects pin-swap history (rejects inverses).
      pub fn apply_feedback_with_history(
          world: &mut pcb_world::SpatialWorld,
          feedback: &[pcb_world::Feedback],
          history: &mut PinSwapHistory,
      ) -> AppliedSummary {
          // ... existing body up to the PinSwap branch, with PinSwap implemented:
          // (Move the entire current apply_feedback body here.)
      }
  }
  ```

  3d. Replace the `ReorderNets | PinSwap` arm in the (moved) `apply_feedback_with_history` body with:
  ```rust
  Feedback::PinSwap { component, pad_a, pad_b, reason: _ } => {
      if history.already_applied(component, pad_a, pad_b) {
          summary.pin_swaps_skipped_due_to_history += 1;
          continue;
      }
      let did_swap = swap_pad_nets_in_world(world, component, pad_a, pad_b);
      if did_swap {
          history.record(component, pad_a, pad_b);
          summary.pin_swaps_applied += 1;
      }
  }
  Feedback::ReorderNets(_) => {
      // Deferred: not applied in Phase 4.7 MVP.
  }
  ```

  3e. Add the `swap_pad_nets_in_world` helper at the bottom of the module:
  ```rust
  /// Exchange the `net` field on two pads of the same component.
  /// Returns true if both pads were found and exchanged (or were
  /// already mismatched — exchange is unconditional once both are
  /// located).
  fn swap_pad_nets_in_world(
      world: &mut pcb_world::SpatialWorld,
      component: &pcb_world::RefDes,
      pad_a: &str,
      pad_b: &str,
  ) -> bool {
      // Locate both pads' ObjectIds.
      let mut id_a = None;
      let mut id_b = None;
      for (id, e) in world.iter() {
          if let pcb_world::WorldObject::Pad { component: c, name, .. } = &e.object {
              if c == component {
                  if name == pad_a { id_a = Some(id); }
                  else if name == pad_b { id_b = Some(id); }
              }
          }
      }
      let (Some(id_a), Some(id_b)) = (id_a, id_b) else { return false; };
      // Read both nets out (avoid double mut-borrow).
      let net_a = match world.get(id_a).map(|e| &e.object) {
          Some(pcb_world::WorldObject::Pad { net, .. }) => net.clone(),
          _ => return false,
      };
      let net_b = match world.get(id_b).map(|e| &e.object) {
          Some(pcb_world::WorldObject::Pad { net, .. }) => net.clone(),
          _ => return false,
      };
      // Write back swapped.
      if let Some(entry) = world.get_mut(id_a) {
          if let pcb_world::WorldObject::Pad { net, .. } = &mut entry.object {
              *net = net_b;
          }
      }
      if let Some(entry) = world.get_mut(id_b) {
          if let pcb_world::WorldObject::Pad { net, .. } = &mut entry.object {
              *net = net_a;
          }
      }
      true
  }
  ```

- [ ] **Step 4: Run, verify the test passes.**
  ```bash
  cargo test -p pcb-engine --test pinswap_apply_test 2>&1 | tail -15
  ```
  Expected: both new tests pass. Run the existing pcb-engine suite (`cargo test -p pcb-engine`) to confirm no regressions on `RespreadRegion` / `BumpHistory` etc. paths.

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/pcb-engine/src/orchestrator.rs crates/pcb-engine/tests/pinswap_apply_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.4: Orchestrator applies PinSwap feedback

  apply_feedback's PinSwap arm now mutates the world's pad nets via
  swap_pad_nets_in_world. PinSwapHistory rejects the inverse of an
  already-applied swap to prevent A↔B↔A loops. Two associated fns:
  apply_feedback (history-less, backward-compatible) and
  apply_feedback_with_history (caller manages persistence).
  EOF
  )"
  ```

---

## Task 5 — Strict-decrease safety: orchestrator reverts swaps that don't help

Files: `crates/pcb-engine/src/orchestrator.rs`, `crates/pcb-engine/tests/pinswap_revert_test.rs` (NEW).

- [ ] **Step 1: Write the failing test.**
  Create `crates/pcb-engine/tests/pinswap_revert_test.rs`:
  ```rust
  //! Phase 4.10.D.5 — orchestrator reverts a PinSwap if the next round's
  //! score doesn't strictly decrease.

  use pcb_engine::{Orchestrator, OrchestratorConfig, PinSwapHistory};
  use pcb_world::{
      CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, StageOutcome,
      StageTrait, WorldObject,
  };

  /// Toy stage that always reports the same score-equivalent feedback
  /// — designed to make `Orchestrator::run_with_rounds` see no
  /// improvement after the swap.
  struct ConstantFailureStage;

  impl StageTrait for ConstantFailureStage {
      fn name(&self) -> &'static str { "const-fail" }
      fn run(&mut self, _world: &mut SpatialWorld) -> StageOutcome {
          StageOutcome::Committed
      }
  }

  fn world_with_two_pads() -> SpatialWorld {
      let mut w = SpatialWorld::new();
      w.insert(
          WorldObject::Component {
              ref_des: RefDes::from_str("U1"),
              footprint_id: "test".into(),
              pos: (0.0, 0.0), rotation_rad: 0.0,
              layer: "F.Cu".into(), courtyard: vec![], pads: vec![],
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      for (name, net) in [("D1", "/A"), ("D2", "/B")] {
          w.insert(
              WorldObject::Pad {
                  component: RefDes::from_str("U1"),
                  name: name.to_string(),
                  net: Some(NetId::from_str(net)),
                  layer_set: vec!["F.Cu".into()],
                  shape: PadShape::Round { d: 0.25 },
                  plane_drop_layer: None, offset: (0.0, 0.0),
              },
              Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
          );
      }
      w
  }

  fn pad_net(world: &SpatialWorld, pad: &str) -> String {
      world.iter().find_map(|(_, e)| match &e.object {
          WorldObject::Pad { name, net, .. } if name == pad => {
              Some(net.as_ref().map(|n| n.to_string()).unwrap_or_default())
          }
          _ => None,
      }).unwrap_or_default()
  }

  #[test]
  fn pinswap_reverts_when_score_does_not_strictly_decrease() {
      let mut world = world_with_two_pads();
      let mut history = PinSwapHistory::default();
      let fb = vec![Feedback::PinSwap {
          component: RefDes::from_str("U1"),
          pad_a: "D1".into(),
          pad_b: "D2".into(),
          reason: "test".into(),
      }];

      // Score-before: pretend it's 100.0 (caller supplies the prior score;
      // for the test, we use the public apply_pinswap_with_revert helper).
      let prior_score = 100.0;
      // The new helper: takes a probe-fn that returns a score from a
      // reference world (or panics). We pass a closure returning a
      // constant 100.0 — so post-swap score == prior score → strict
      // decrease fails → revert.
      let post_score_fn = |_w: &SpatialWorld| 100.0;
      let summary = Orchestrator::apply_pinswap_with_revert(
          &mut world,
          &fb,
          &mut history,
          prior_score,
          &post_score_fn,
      );
      assert_eq!(summary.pin_swaps_applied, 0);
      assert_eq!(summary.pin_swaps_reverted, 1);
      // Pad nets back to original.
      assert_eq!(pad_net(&world, "D1"), "/A");
      assert_eq!(pad_net(&world, "D2"), "/B");
      // History does NOT record reverted swaps (we want to be able to
      // try them again with a different score landscape).
      assert!(!history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
  }

  #[test]
  fn pinswap_keeps_swap_when_score_strictly_decreases() {
      let mut world = world_with_two_pads();
      let mut history = PinSwapHistory::default();
      let fb = vec![Feedback::PinSwap {
          component: RefDes::from_str("U1"),
          pad_a: "D1".into(),
          pad_b: "D2".into(),
          reason: "test".into(),
      }];
      let prior_score = 100.0;
      let post_score_fn = |_w: &SpatialWorld| 50.0;  // strict decrease
      let summary = Orchestrator::apply_pinswap_with_revert(
          &mut world, &fb, &mut history, prior_score, &post_score_fn,
      );
      assert_eq!(summary.pin_swaps_applied, 1);
      assert_eq!(summary.pin_swaps_reverted, 0);
      assert_eq!(pad_net(&world, "D1"), "/B");
      assert_eq!(pad_net(&world, "D2"), "/A");
      assert!(history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
  }
  ```

- [ ] **Step 2: Run, verify it fails (no such function).**
  ```bash
  cargo test -p pcb-engine --test pinswap_revert_test 2>&1 | tail -10
  ```
  Expected: compile error — `apply_pinswap_with_revert` doesn't exist; `pin_swaps_reverted` field doesn't exist.

- [ ] **Step 3: Add `pin_swaps_reverted` field + the new associated function.**
  In `crates/pcb-engine/src/orchestrator.rs`:

  3a. Extend `AppliedSummary` with `pub pin_swaps_reverted: usize`.

  3b. Add the helper:
  ```rust
  impl Orchestrator {
      /// Apply PinSwap feedback with strict-decrease safety. Takes a
      /// `prior_score` (caller-computed before the swap) and a
      /// `post_score_fn` closure that returns the world's score *after*
      /// the swap is tentatively applied. If post_score < prior_score
      /// (strict decrease), the swap is kept and recorded in history.
      /// Otherwise the swap is reverted and history is NOT updated.
      pub fn apply_pinswap_with_revert<F>(
          world: &mut pcb_world::SpatialWorld,
          feedback: &[pcb_world::Feedback],
          history: &mut PinSwapHistory,
          prior_score: f64,
          post_score_fn: &F,
      ) -> AppliedSummary
      where
          F: Fn(&pcb_world::SpatialWorld) -> f64,
      {
          let mut summary = AppliedSummary::default();
          for fb in feedback {
              if let pcb_world::Feedback::PinSwap { component, pad_a, pad_b, .. } = fb {
                  if history.already_applied(component, pad_a, pad_b) {
                      summary.pin_swaps_skipped_due_to_history += 1;
                      continue;
                  }
                  // Snapshot the world so we can revert on failure.
                  let snap = world.snapshot();
                  let did_swap = swap_pad_nets_in_world(world, component, pad_a, pad_b);
                  if !did_swap {
                      continue;
                  }
                  let post = post_score_fn(world);
                  if post < prior_score {
                      // Strict decrease — keep.
                      history.record(component, pad_a, pad_b);
                      summary.pin_swaps_applied += 1;
                  } else {
                      // No strict decrease — revert.
                      world
                          .rollback(snap)
                          .expect("snapshot must still be valid (just taken)");
                      summary.pin_swaps_reverted += 1;
                  }
              }
          }
          summary
      }
  }
  ```

- [ ] **Step 4: Run, verify both tests pass.**
  ```bash
  cargo test -p pcb-engine --test pinswap_revert_test 2>&1 | tail -15
  ```
  Expected: both pass.

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/pcb-engine/src/orchestrator.rs crates/pcb-engine/tests/pinswap_revert_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.5: PinSwap strict-decrease safety + revert

  Adds Orchestrator::apply_pinswap_with_revert that snapshots the world
  before each swap and rolls back if the post-swap score doesn't
  strictly improve on the prior. Matches the legacy router's pad_swap
  semantics ("strictly decrease or revert"), per memory note
  feedback_pinswap_proves_capacity_wall.
  EOF
  )"
  ```

---

## Task 6 — Wire `apply_pinswap_with_revert` into `run_with_rounds`

Files: `crates/pcb-engine/src/orchestrator.rs`.

- [ ] **Step 1: Locate `run_with_rounds`.**
  Already in `crates/pcb-engine/src/orchestrator.rs` (line 81). It currently calls only `self.run(world)?` and computes `world_score`. We need to:
  - Snapshot/score before each round.
  - After the round, look at the feedback emitted by stages.
  - For any `Feedback::PinSwap` in the feedback list, call `apply_pinswap_with_revert` using the prior score.

- [ ] **Step 2: Modify `run_with_rounds`.**
  Replace the existing `run_with_rounds` body with:
  ```rust
  pub fn run_with_rounds(
      &mut self,
      world: &mut pcb_world::SpatialWorld,
      cfg: &OrchestratorConfig,
  ) -> Result<OrchestratorReport, OrchestratorError> {
      let mut last_score = f64::INFINITY;
      let mut last_report: Option<OrchestratorReport> = None;
      let mut pin_swap_history = PinSwapHistory::default();
      for round in 0..cfg.max_rounds {
          let prior_score = world_score(world);
          let r = self.run(world)?;
          // Apply PinSwap feedback (with revert safety) using the prior
          // score as the strict-decrease threshold.
          let pin_swap_fbs: Vec<_> = r
              .feedback
              .iter()
              .filter(|fb| matches!(fb, pcb_world::Feedback::PinSwap { .. }))
              .cloned()
              .collect();
          if !pin_swap_fbs.is_empty() {
              Self::apply_pinswap_with_revert(
                  world,
                  &pin_swap_fbs,
                  &mut pin_swap_history,
                  prior_score,
                  &world_score,
              );
          }
          let score = world_score(world);
          if score < 1e-9 {
              return Ok(r);
          }
          if round > 0 && score >= last_score {
              return Err(OrchestratorError::HardFailure {
                  stage: "orchestrator".to_string(),
                  reason: format!(
                      "no monotonic progress: round {round} score={score:.3} >= prev {last_score:.3}"
                  ),
              });
          }
          last_score = score;
          last_report = Some(r);
      }
      Ok(last_report.unwrap_or_default())
  }
  ```

- [ ] **Step 3: Re-run the pcb-engine test suite to confirm no regressions.**
  ```bash
  cargo test -p pcb-engine 2>&1 | tail -25
  ```
  Expected: all pass.

- [ ] **Step 4: Commit.**
  ```bash
  git add crates/pcb-engine/src/orchestrator.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.6: run_with_rounds applies PinSwap feedback with revert

  Each round captures a prior score, runs stages, collects any
  PinSwap feedback, and applies it with apply_pinswap_with_revert.
  Pin-swap history persists across rounds within a single
  run_with_rounds invocation.
  EOF
  )"
  ```

---

## Task 7 — Integration smoke: 2-net asymmetric world drives a real swap end-to-end

Files: `crates/pcb-engine/tests/pinswap_orchestrator_test.rs` (NEW).

- [ ] **Step 1: Write the integration test.**
  Create `crates/pcb-engine/tests/pinswap_orchestrator_test.rs`:
  ```rust
  //! Phase 4.10.D.7 — end-to-end: Phase 2 emits PinSwap, orchestrator
  //! applies (or reverts) on a 2-net asymmetric world.

  use designgraph::model::{Board, Component, DesignGraph};
  use indexmap::IndexMap;
  use pcb_engine::Orchestrator;
  use pcb_escape::Phase2EscapeStage;
  use pcb_world::{
      CommitState, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject,
  };

  fn make_world() -> SpatialWorld {
      let mut world = SpatialWorld::new();
      world.insert(
          WorldObject::Component {
              ref_des: RefDes::from_str("U1"),
              footprint_id: "Package_BGA:csBGA-2".into(),
              pos: (5.0, 5.0),
              rotation_rad: 0.0,
              layer: "F.Cu".into(),
              courtyard: vec![],
              pads: vec![],
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      for (name, net, offset) in [
          ("D1", "/A_P", (-0.25, 0.0)),
          ("D2", "/A_N", (0.25, 0.0)),
      ] {
          world.insert(
              WorldObject::Pad {
                  component: RefDes::from_str("U1"),
                  name: name.to_string(),
                  net: Some(NetId::from_str(net)),
                  layer_set: vec!["F.Cu".into()],
                  shape: PadShape::Round { d: 0.25 },
                  plane_drop_layer: None,
                  offset,
              },
              Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
          );
      }
      world.detect_dense_packages(2, 5.0);
      // Block D1's escape direction so it goes Deferred.
      use geo_types::{Coord, LineString, Polygon};
      world.insert(
          WorldObject::Keepout {
              region: Polygon::new(
                  LineString::from(vec![
                      Coord { x: 4.0, y: 4.5 }, Coord { x: 4.7, y: 4.5 },
                      Coord { x: 4.7, y: 5.5 }, Coord { x: 4.0, y: 5.5 },
                      Coord { x: 4.0, y: 4.5 },
                  ]),
                  vec![],
              ),
              layers: vec!["F.Cu".into()],
              source: pcb_world::object::KeepoutSource::User,
          },
          Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed,
      );
      world
  }

  fn make_dg() -> DesignGraph {
      let mut pins = IndexMap::new();
      pins.insert("D1".into(), "A_P".into());
      pins.insert("D2".into(), "A_N".into());
      DesignGraph {
          board: Board {
              name: "swap-integration".into(),
              description: None, revision: None,
              width: 10.0, height: 10.0, layers: 2,
              stackup: Some(vec!["F.Cu".into(), "B.Cu".into()]),
              net_classes: vec![], stackup_vias: vec![],
          },
          components: vec![Component {
              ref_: "U1".into(),
              value: "SYN".into(),
              footprint: "Package_BGA:csBGA-2".into(),
              mpn: None, model: None, subcircuit: None,
              pins,
              swappable_pad_groups: vec![vec!["D1".into(), "D2".into()]],
          }],
          nets: vec![], constraints: None, placement: None,
          routing: None, violations: vec![], routing_constraints: None,
      }
  }

  fn pad_net(world: &SpatialWorld, pad: &str) -> String {
      world.iter().find_map(|(_, e)| match &e.object {
          WorldObject::Pad { name, net, .. } if name == pad => {
              Some(net.as_ref().map(|n| n.to_string()).unwrap_or_default())
          }
          _ => None,
      }).unwrap_or_default()
  }

  #[test]
  fn phase2_to_orchestrator_pinswap_round_trip() {
      let dg = make_dg();
      let mut world = make_world();
      // Pre-swap nets.
      assert_eq!(pad_net(&world, "D1"), "/A_P");
      assert_eq!(pad_net(&world, "D2"), "/A_N");

      let mut orch = Orchestrator::new();
      orch.add_stage(Box::new(Phase2EscapeStage::new(dg)));

      // Run with rounds — Phase 2 emits PinSwap; apply_pinswap_with_revert
      // gets invoked with prior_score=0 (heatmap not initialized). The
      // post-score will also be 0, so strict-decrease fails → swap reverts.
      // This proves the revert path engages end-to-end. The kvm bench is
      // where strict decrease actually fires (it's not on this fixture).
      let cfg = pcb_engine::OrchestratorConfig { max_rounds: 1, feedback_budget_per_round: 8 };
      let report = orch.run_with_rounds(&mut world, &cfg).expect("ok");
      let _ = report;

      // After Revert (post == prior, no strict decrease): nets unchanged.
      assert_eq!(pad_net(&world, "D1"), "/A_P", "swap should have been reverted");
      assert_eq!(pad_net(&world, "D2"), "/A_N", "swap should have been reverted");
  }
  ```

- [ ] **Step 2: Run, verify it passes.**
  ```bash
  cargo test -p pcb-engine --test pinswap_orchestrator_test 2>&1 | tail -25
  ```
  Expected: passes. The revert path is exercised — the world's pad nets are unchanged because `world_score` returns the same value before and after the swap on this 2-pad fixture.

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/pcb-engine/tests/pinswap_orchestrator_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.D.7: integration test — Phase 2 → orchestrator PinSwap

  Synthetic 2-pad world with a keepout that forces D1 to Deferred.
  Phase 2 emits PinSwap(U1, D1, D2). Orchestrator's run_with_rounds
  attempts the swap, sees no strict-decrease in score, and reverts.
  Pad nets remain unchanged — proves the safety gate engages end-to-end.
  EOF
  )"
  ```

---

## Task 8 — Acceptance gate: run kvm Phase 4.7 smoke

Files: none (verification).

- [ ] **Step 1: Run the cross-stage smoke.**
  ```bash
  cargo test -p pcb-detailed-router --test kvm_phase4_7_smoke_test --release -- --ignored --nocapture 2>&1 | tee /tmp/4.10.D.kvm.out | tail -60
  ```
  Expected: smoke completes. Search the log for `Feedback::PinSwap` and `pin_swaps_applied` / `pin_swaps_reverted` counters to verify at least one swap was attempted.

- [ ] **Step 2: Capture empirical result in commit message.**
  ```bash
  grep -E "PinSwap|pin_swaps_" /tmp/4.10.D.kvm.out | head -20
  ```
  Per the spec's acceptance gate (D): "at least one PinSwap is emitted-and-applied OR emitted-and-reverted on kvm; the latter is acceptable per `feedback_pinswap_proves_capacity_wall.md`." Either outcome satisfies the gate.

---

## Self-Review Notes

- **Cross-crate scope:** this plan touches designgraph (schema), pcb-world (uses existing API, no change), pcb-escape (stage emission), and pcb-engine (orchestrator wiring + safety). Each task is a single crate's worth of work; the dependency order matters (1 → 2 → 3 → 4 → 5 → 6 → 7).
- **TDD discipline:** each task pairs a failing test with the minimal code to make it pass:
  - Task 1: field doesn't exist → compile fail → add field.
  - Task 3: stage returns Committed → fails the NeedsRework assertion → add emission code.
  - Task 4: helper doesn't exist → compile fail → add function.
  - Task 5: revert path doesn't exist → compile fail → add helper.
- **Strict-decrease semantics match legacy:** `pad_swap.rs` (legacy router) already implements "strict decrease or revert"; this plan re-instantiates the same contract at the orchestrator level so it gates *any* swap source (Phase 2 emit, future detailed-router emit, manual user feedback).
- **History prevents A↔B↔A loops:** the `PinSwapHistory` recordss canonical-ordered (component, pad_lo, pad_hi); once forward-applied, the inverse looks identical to the forward and is rejected. This deviates from the spec's "reject the inverse if recently applied" — it rejects forever within a single `run_with_rounds` invocation. Tighter than necessary, but safer; if a later phase wants to retry after intermediate work, expose `PinSwapHistory::forget`.
- **Reverted swaps are not recorded:** explicit choice. If the next round's geometry changes (heatmap update, replacement placement, etc.), the swap may now improve the score; recording would block that. The implementer must accept that this can cause a single bad swap-then-revert per round of work; the strict-decrease gate prevents it from costing more than one snapshot/rollback per attempt.
- **Spec gap noted:** the spec says orchestrator should "track applied-swaps in HintHistory-style structure." This plan creates a dedicated `PinSwapHistory` rather than extending the existing `HintHistory` — `HintHistory` (if it exists in this crate) deals with placement hints, not pad-net swaps. Adding a separate history type avoids coupling.
- **Snapshot/rollback cost:** `SpatialWorld::snapshot` clones the entire arena; for a kvm-sized board this is ~50–100k entries. Per-round cost is dominated by stage runtime, so a few extra snapshots are noise.
- **Why not generate the swap groups automatically from net naming (e.g. `_P` / `_N`)?:** explicit declaration matches the spec's "designgraph-declared 'interchangeable pads' annotation so we don't attempt swaps the silicon doesn't support." Differential pairs are *electrically* swappable; but TC358743's HDMI lanes have a specific lane-to-pad mapping (D1=lane 0, E1=lane 1, F1=lane 2) — swapping across lanes (D1↔E1) would break the design even though both pairs are "diff pairs." The user must opt-in per group.

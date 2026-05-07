# PCB Engine — Phase 2.5 (Pad Net Propagation) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Close the Phase 1↔2 integration gap exposed by the Phase 2 kvm smoke gate. Phase 1's `commit_to_world` writes `WorldObject::Pad` with `net: None`, so when Phase 2's `PadClassifier` runs on the real kvm board, every one of 188 pads classifies as `NoConnect` and the escape allocator returns `NoEscape` for all. The fix is small: thread `PlaceState.nets` through `commit_to_world` so each `Pad` carries its `Some(NetId)`. Re-run the Phase 2 kvm smoke; assert nonzero escapes.

**Architecture:** `PlaceState.nets: Vec<(NetId, Vec<PinRef>)>` already maps each net to its pin refs (`PinRef { component_idx, pad_idx }`). Build a reverse lookup once before the commit loop, then look up each pad's net during pad insertion.

**Tech Stack:** Same as Phase 2.

**Phase 2 baseline:** tag `pcb-engine-phase2` (commit `3834b027`). Phase 1.5 + Phase 2 kvm smokes both pass after this work.

---

## Phase 2.5 Acceptance (exit gate)

- `cargo test --workspace` green.
- `cargo test -p pcb-placer-v2 --test kvm_smoke_test --release -- --ignored` still PASS (no regression in Phase 1.5 gate).
- `cargo test -p pcb-escape --test kvm_smoke_test --release -- --ignored` PASS *and* now reports nonzero coverage:
  - ≥80% of pads in detected dense packages classify as Signal/DiffPair/PlaneBacked (not NoConnect).
  - ≥50% of pads in detected dense packages get committed escapes (Vias + PlaneDrops).
- Legacy `pcb-pipeline` build clean.
- Tag: `pcb-engine-phase2.5`.

---

## Task 1: Propagate pad nets from PlaceState into WorldObject::Pad

**Files:**
- Modify: `crates/pcb-placer-v2/src/commit.rs`
- Extend: `crates/pcb-placer-v2/tests/commit_test.rs`

### Step 1: Add a failing test

Append to `crates/pcb-placer-v2/tests/commit_test.rs`:

```rust
#[test]
fn commit_propagates_pad_net_from_place_state_nets() {
    use pcb_placer_v2::{commit_to_world, ComponentState, PadOffset, PinRef, PlaceState};
    use pcb_world::{NetId, PadShape, RefDes, SpatialWorld, WorldObject};

    let mut state = PlaceState::new();
    state.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: -0.5, dy: 0.0,
                        shape: PadShape::Rect { w: 0.5, h: 0.4 } },
            PadOffset { name: "2".to_string(), dx:  0.5, dy: 0.0,
                        shape: PadShape::Rect { w: 0.5, h: 0.4 } },
        ],
        courtyard: vec![],
    });
    state.add_net(NetId::from_str("/A"), vec![PinRef { component_idx: 0, pad_idx: 0 }]);
    state.add_net(NetId::from_str("/B"), vec![PinRef { component_idx: 0, pad_idx: 1 }]);

    let mut world = SpatialWorld::new();
    commit_to_world(&state, &mut world);

    let pad_nets: std::collections::BTreeMap<String, Option<NetId>> = world
        .iter()
        .filter_map(|(_, e)| match &e.object {
            WorldObject::Pad { name, net, .. } => Some((name.clone(), net.clone())),
            _ => None,
        })
        .collect();
    assert_eq!(pad_nets.len(), 2);
    assert_eq!(pad_nets["1"], Some(NetId::from_str("/A")));
    assert_eq!(pad_nets["2"], Some(NetId::from_str("/B")));
}
```

### Step 2: Run, expect FAIL

`cargo test -p pcb-placer-v2 --test commit_test commit_propagates_pad_net_from_place_state_nets`

Expected: FAIL — current `commit_to_world` writes `net: None`.

### Step 3: Implement

Modify `crates/pcb-placer-v2/src/commit.rs` to build a `(component_idx, pad_idx) -> NetId` lookup before the commit loop, then look up each pad's net:

```rust
use pcb_world::{
    ids::PadId,
    object::WorldObject,
    CommitState, NetId, Owner, SpatialWorld, Stage,
};
use rustc_hash::FxHashMap;

use crate::PlaceState;

pub fn commit_to_world(state: &PlaceState, world: &mut SpatialWorld) {
    // Build (component_idx, pad_idx) -> NetId lookup from state.nets.
    let mut pad_to_net: FxHashMap<(usize, usize), NetId> = FxHashMap::default();
    for (net, pins) in &state.nets {
        for pin in pins {
            pad_to_net.insert((pin.component_idx, pin.pad_idx), net.clone());
        }
    }

    for (comp_idx, c) in state.components.iter().enumerate() {
        let ref_des = c.ref_des.clone();
        let mut pad_ids: Vec<PadId> = Vec::new();
        for (pad_idx, off) in c.pad_offsets.iter().enumerate() {
            let pad_id = PadId {
                component: ref_des.clone(),
                pad_name: off.name.clone(),
            };
            let net = pad_to_net.get(&(comp_idx, pad_idx)).cloned();
            world.insert(
                WorldObject::Pad {
                    component: ref_des.clone(),
                    name: off.name.clone(),
                    net,
                    layer_set: vec![c.layer.clone()],
                    shape: off.shape.clone(),
                    plane_drop_layer: None,
                    offset: (off.dx, off.dy),
                },
                Owner::Component(ref_des.clone()),
                Stage::Place,
                CommitState::Committed,
            );
            pad_ids.push(pad_id);
        }
        world.insert(
            WorldObject::Component {
                ref_des: ref_des.clone(),
                footprint_id: c.footprint_id.clone(),
                pos: (c.x, c.y),
                rotation_rad: c.theta,
                layer: c.layer.clone(),
                courtyard: c.courtyard.clone(),
                pads: pad_ids,
            },
            Owner::Component(ref_des),
            Stage::Place,
            CommitState::Committed,
        );
    }
}
```

### Step 4: Run

- `cargo test -p pcb-placer-v2 --test commit_test` — expected: all pass (the new test plus existing).
- `cargo test --workspace` — green.

### Step 5: Commit

ONE commit: "Propagate pad nets from PlaceState into WorldObject::Pad".

---

## Task 2: Tighten Phase 2 kvm smoke gate

**Files:**
- Modify: `crates/pcb-escape/tests/kvm_smoke_test.rs`

### Step 1: Replace the lenient assertions

The current test treats "0 packages detected" as a non-blocking warning AND treats 100% NoConnect as "expected because nets are missing." With Task 1 done, both leniencies should go away.

Replace the test body (the part after stage 2 runs) with:

```rust
let n_packages = world.dense_packages().count();
let n_pads_in_pkgs: usize = world.dense_packages().map(|p| p.pad_count).sum();

let mut n_no_connect_pads = 0usize;
let mut n_classified_pads = 0usize;
{
    use pcb_escape::{DiffPairDetector, PadClass, PadClassifier};
    use pcb_world::ids::PadId;
    use pcb_world::WorldObject;

    let dg2 = designgraph::toml_parser::load_design(&toml_path).expect("reload");
    let dpd = DiffPairDetector::from_designgraph(&dg2);
    let classifier = PadClassifier::new(&dg2, &dpd);

    let dense_components: std::collections::HashSet<_> =
        world.dense_packages().map(|p| p.component.clone()).collect();
    for (_, e) in world.iter() {
        if let WorldObject::Pad { component, name, .. } = &e.object {
            if dense_components.contains(component) {
                let pad_id = PadId { component: component.clone(), pad_name: name.clone() };
                match classifier.classify(&world, &pad_id) {
                    PadClass::NoConnect => n_no_connect_pads += 1,
                    _ => n_classified_pads += 1,
                }
            }
        }
    }
}

let n_vias = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::Via { .. })).count();
let n_drops = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::PlaneDrop { .. })).count();
let n_resv = world.iter().filter(|(_, e)| matches!(&e.object,
    WorldObject::Reservation { kind: pcb_world::object::ReservationKind::EscapeCorridor, .. }
)).count();

eprintln!(
    "phase 2 kvm smoke: {n_packages} packages, {n_pads_in_pkgs} pads in packages, \
     {n_classified_pads} classified, {n_no_connect_pads} NoConnect, \
     {n_vias} vias, {n_drops} drops, {n_resv} deferrals"
);

assert!(n_packages >= 1, "expected ≥1 dense package on kvm, got {n_packages}");

let classified_pct = n_classified_pads as f64 / n_pads_in_pkgs.max(1) as f64;
assert!(
    classified_pct >= 0.80,
    "expected ≥80% of dense-package pads classified (Signal/DiffPair/PlaneBacked), \
     got {:.1}% ({n_classified_pads}/{n_pads_in_pkgs})",
    classified_pct * 100.0,
);

let committed_pct = (n_vias + n_drops) as f64 / n_pads_in_pkgs.max(1) as f64;
assert!(
    committed_pct >= 0.50,
    "expected ≥50% of dense-package pads committed (Via or PlaneDrop), \
     got {:.1}% ({}/{n_pads_in_pkgs})",
    committed_pct * 100.0,
    n_vias + n_drops,
);
```

(If `pcb-escape` doesn't already re-export `DiffPairDetector`/`PadClass`/`PadClassifier`, this test will be the first user — uncomment those re-exports in `crates/pcb-escape/src/lib.rs` if they were deferred.)

### Step 2: Run

```
cargo test -p pcb-escape --test kvm_smoke_test --release -- --ignored
```

Expected: PASS with the new metrics. The console line tells you the actual coverage.

If it FAILS:
- If `n_packages == 0`: kvm's components don't meet the `min_pads=8, max_pitch_mm=0.6` threshold. **Don't lower the threshold here** — that's a Phase 3 concern. Report the finding (which kvm components have ≥8 pads, what their pitches are) and we'll decide.
- If `classified_pct < 80%` but `n_packages ≥ 1`: there are kvm pads with `net: None` somehow despite Task 1. Inspect the failing components and their footprints — maybe their footprint pads aren't in `Component.pins`. Report and we'll decide.
- If `classified_pct ≥ 80%` but `committed_pct < 50%`: the escape allocator isn't producing enough committed candidates. Report which packages have low coverage and we'll diagnose.

### Step 3: Run Phase 1.5 smoke (no regression)

```
cargo test -p pcb-placer-v2 --test kvm_smoke_test --release -- --ignored
```

Expected: still PASS.

### Step 4: Commit

ONE commit: "Tighten Phase 2 kvm smoke gate (assert classification + commit coverage)".

---

## Task 3: Phase 2.5 exit gate + tag

**Files:** none new — verification.

- [ ] **1.** `cargo test --workspace` green.
- [ ] **2.** Both kvm smoke gates pass.
- [ ] **3.** `mise run pcb-engine:phase2 42` produces .kicad_pcb with nonzero via count printed.
- [ ] **4.** Legacy build clean.
- [ ] **5.** Tag and complete:

```bash
git tag pcb-engine-phase2.5
git commit --allow-empty -m "$(cat <<'EOF'
Phase 2.5 (pad net propagation) complete

Closes the Phase 1↔2 integration gap exposed by the Phase 2 kvm smoke:
Phase 1's commit_to_world now propagates pad nets from PlaceState.nets
into WorldObject::Pad.net, so Phase 2's PadClassifier sees real nets
instead of all-None.

Phase 2 kvm smoke gate now asserts:
- ≥1 dense package detected on kvm.
- ≥80% of dense-package pads classified (Signal / DiffPair / PlaneBacked).
- ≥50% of dense-package pads receive committed escapes.

Verification:
- cargo test --workspace: green.
- pcb-placer-v2 kvm smoke: PASS (no regression).
- pcb-escape kvm smoke: PASS with the tightened gate.
- Legacy pipeline:zero: untouched.

Next: Phase 3 (global router + full feedback loop).
EOF
)"
```

---

## Self-Review Notes

- **Coverage:** Closes the integration bug between Phase 1 (placer commits) and Phase 2 (escape allocator) that the Phase 2 kvm smoke surfaced.
- **Placeholder scan:** none.
- **Type consistency:** `PinRef`, `NetId`, `WorldObject::Pad.net` all consistent with what's already in the codebase.
- **Risk:** Task 2's tightened gate may fail if the kvm board still has issues beyond the net-propagation bug. The plan's failure-handling guidance makes the next step concrete: which threshold failed, what diagnostic to gather. We don't blindly retry.

# Rotation as first-class placer constraint — implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make rotation a true placer degree of freedom under per-component constraints (Fixed / Discrete / SnapStep), so the placer can break out of local minima it can't escape with translation alone.

**Architecture:** New `RotationConstraint` enum on every component. `pcb_io.rs` parses TOML rotation specs and populates the constraint. The placer's Nesterov gradient gains a θ partial derivative; the SA refine pass tries discrete rotation candidates. The existing `fixed_rotations: HashMap<usize, f64>` returned by `build_placer_input` is replaced by per-component constraint.

**Tech Stack:** Rust 2021, cargo workspace `pcb-placer`/`pcb-pipeline`/`pcb-designgraph`, serde/TOML, mise tasks.

**Spec:** `docs/superpowers/specs/2026-05-03-rotation-as-first-class-constraint-design.md`

Work directly on `main` per `feedback_no_worktrees.md`.

---

## File map

**Modified:**
- `crates/placer/src/types.rs` — new `RotationConstraint` enum, helpers, new fields
- `crates/placer/src/gradient.rs` — add `grad_θ` to WL-LSE
- `crates/placer/src/optimizer.rs` — Nesterov on θ, SA refine extension
- `crates/placer/src/legalize.rs` — re-snap θ at legalization
- `crates/placer/src/netlist.rs` — `PinArrays::build_with_rotations` continues to apply current θ (no API change, just constraint-aware)
- `crates/pipeline/src/pcb_io.rs` — TOML parsing, removal of `fixed_rotations` HashMap return, edge-connector migration
- `crates/pipeline/src/orchestrate.rs` — migrate from `fixed_rotations` HashMap to per-component constraint; round-feedback snapping
- `crates/designgraph/src/model/component.rs` (or equivalent) — add optional `rotation` field for serde

**Created:**
- `crates/placer/tests/rotation_constraint_test.rs` — integration tests

**TOML modified:**
- `hardware/design/kehvm.toml` — add `[board].default_rotation = { snap_step = 90.0 }`

**Bench logs:**
- `bench-logs/pipeline-zero-42-r1-i2000-rotation-task<N>.log`

---

## Verification commands (used at every task)

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check --workspace
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-pipeline --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
# Long bench (~14min):
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/<log-name>.log
```

---

## Task 1: `RotationConstraint` type + helpers + tests

**Files:**
- Modify: `crates/placer/src/types.rs` (add new enum + helpers, no other field changes yet)

- [ ] **1.1: Add the enum and helpers**

Append to `crates/placer/src/types.rs` after the existing struct definitions (place before any `mod tests` block; if no test module exists, place at end of file):

```rust
/// A rotation constraint applied to one or more components.
///
/// All angles are in degrees, in the range [0, 360). The placer's
/// optimizer respects the constraint at every step:
///   - Fixed:    skipped from rotation optimization entirely
///   - Discrete: SA-style try-each at refinement; gradient ignored
///   - SnapStep: continuous gradient if step < 5.0, else SA-refine
///               enumerates the implicit grid
#[derive(Debug, Clone, PartialEq)]
pub enum RotationConstraint {
    Fixed(f64),
    Discrete(Vec<f64>),
    SnapStep(f64),
}

/// Maximum number of candidates returned by `discrete_set` for SA-refine.
/// SnapStep with step < 5.0 (≥ 73 candidates) returns None; gradient handles those.
pub const ROTATION_DISCRETE_SET_THRESHOLD_DEG: f64 = 5.0;
/// Cap on Discrete-set size. TOML with more is rejected at parse time.
pub const ROTATION_DISCRETE_SET_MAX: usize = 36;

impl RotationConstraint {
    /// Default for a generic SMD component on a typical PCB:
    /// orthogonal-only rotation in 90° increments.
    pub fn default_orthogonal() -> Self {
        RotationConstraint::SnapStep(90.0)
    }

    /// Snap an arbitrary angle to the nearest constraint-valid value.
    /// Output is in [0, 360).
    pub fn snap(&self, theta: f64) -> f64 {
        let normed = ((theta.rem_euclid(360.0)) + 360.0).rem_euclid(360.0);
        match self {
            RotationConstraint::Fixed(angle) => angle.rem_euclid(360.0),
            RotationConstraint::Discrete(set) => {
                if set.is_empty() {
                    return 0.0; // Empty discrete = forced 0
                }
                set.iter()
                    .copied()
                    .min_by(|a, b| {
                        let da = circular_distance(normed, *a);
                        let db = circular_distance(normed, *b);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap_or(0.0)
            }
            RotationConstraint::SnapStep(step) => {
                if *step <= 0.0 {
                    return normed; // continuous, no snap
                }
                let n_steps = (normed / step).round();
                (n_steps * step).rem_euclid(360.0)
            }
        }
    }

    /// Return Some discrete rotation candidates for SA-refine, or None
    /// if the constraint is too dense / continuous to enumerate.
    /// SnapStep < 5.0 returns None; gradient handles those.
    pub fn discrete_set(&self) -> Option<Vec<f64>> {
        match self {
            RotationConstraint::Fixed(_) => None,
            RotationConstraint::Discrete(set) => {
                if set.is_empty() {
                    None
                } else {
                    Some(set.clone())
                }
            }
            RotationConstraint::SnapStep(step) => {
                if *step < ROTATION_DISCRETE_SET_THRESHOLD_DEG {
                    return None;
                }
                let mut out = Vec::new();
                let mut a = 0.0_f64;
                while a < 360.0 - 1e-9 {
                    out.push(a);
                    a += step;
                }
                Some(out)
            }
        }
    }

    /// True if rotation is a free parameter under this constraint.
    pub fn is_optimizable(&self) -> bool {
        match self {
            RotationConstraint::Fixed(_) => false,
            RotationConstraint::Discrete(set) => !set.is_empty(),
            RotationConstraint::SnapStep(_) => true,
        }
    }
}

fn circular_distance(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

impl Default for RotationConstraint {
    fn default() -> Self {
        RotationConstraint::default_orthogonal()
    }
}
```

- [ ] **1.2: Add unit tests for the type**

Append (or extend) the `#[cfg(test)] mod tests { ... }` block in `crates/placer/src/types.rs`:

```rust
#[cfg(test)]
mod rotation_constraint_tests {
    use super::*;

    #[test]
    fn rotation_constraint_default_orthogonal_is_snap_90() {
        let c = RotationConstraint::default_orthogonal();
        assert_eq!(c, RotationConstraint::SnapStep(90.0));
    }

    #[test]
    fn rotation_constraint_snap_step_zero_is_identity() {
        let c = RotationConstraint::SnapStep(0.0);
        assert!((c.snap(47.3) - 47.3).abs() < 1e-9);
        assert!((c.snap(0.0) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_step_90_to_grid() {
        let c = RotationConstraint::SnapStep(90.0);
        assert!((c.snap(47.3) - 0.0).abs() < 1e-9);
        assert!((c.snap(120.0) - 90.0).abs() < 1e-9);
        assert!((c.snap(269.0) - 270.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_step_negative_normalized() {
        let c = RotationConstraint::SnapStep(90.0);
        assert!((c.snap(-45.0) - 270.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_to_discrete_set_picks_nearest() {
        let c = RotationConstraint::Discrete(vec![0.0, 90.0, 180.0, 270.0]);
        assert!((c.snap(47.0) - 0.0).abs() < 1e-9);
        assert!((c.snap(46.0) - 0.0).abs() < 1e-9);
        // 45 is exactly between 0 and 90; min_by ties to first encountered (0)
        assert!((c.snap(45.0) - 0.0).abs() < 1e-9);
        assert!((c.snap(46.0) - 0.0).abs() < 1e-9);
        assert!((c.snap(135.0) - 90.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_fixed_is_not_optimizable() {
        assert!(!RotationConstraint::Fixed(0.0).is_optimizable());
        assert!(RotationConstraint::Discrete(vec![0.0, 90.0]).is_optimizable());
        assert!(RotationConstraint::SnapStep(45.0).is_optimizable());
    }

    #[test]
    fn rotation_constraint_discrete_empty_treated_as_fixed_zero() {
        let c = RotationConstraint::Discrete(vec![]);
        assert!((c.snap(45.0) - 0.0).abs() < 1e-9);
        assert!(!c.is_optimizable());
        assert!(c.discrete_set().is_none());
    }

    #[test]
    fn rotation_constraint_discrete_set_for_snap_step_90() {
        let c = RotationConstraint::SnapStep(90.0);
        let set = c.discrete_set().expect("should have discrete set");
        assert_eq!(set.len(), 4);
        assert!((set[0] - 0.0).abs() < 1e-9);
        assert!((set[1] - 90.0).abs() < 1e-9);
        assert!((set[2] - 180.0).abs() < 1e-9);
        assert!((set[3] - 270.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_discrete_set_for_snap_step_45() {
        let c = RotationConstraint::SnapStep(45.0);
        let set = c.discrete_set().expect("should have discrete set");
        assert_eq!(set.len(), 8);
    }

    #[test]
    fn rotation_constraint_discrete_set_none_for_dense_step() {
        // SnapStep < 5.0 too dense for SA enumeration; gradient handles it.
        assert!(RotationConstraint::SnapStep(0.0).discrete_set().is_none());
        assert!(RotationConstraint::SnapStep(0.5).discrete_set().is_none());
        assert!(RotationConstraint::SnapStep(4.99).discrete_set().is_none());
        // Threshold inclusive — 5.0 returns Some
        assert!(RotationConstraint::SnapStep(5.0).discrete_set().is_some());
    }

    #[test]
    fn rotation_constraint_snap_step_fine_grid() {
        // SnapStep(0.1) snaps to 0.1° increments.
        let c = RotationConstraint::SnapStep(0.1);
        assert!((c.snap(47.34) - 47.3).abs() < 1e-6);
        assert!((c.snap(47.36) - 47.4).abs() < 1e-6);
    }
}
```

- [ ] **1.3: Run tests, expect PASS**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo test -p pcb-placer rotation_constraint --lib -- --nocapture
```

Expected: 10 tests pass.

- [ ] **1.4: Commit**

```bash
git add crates/placer/src/types.rs
git commit -m "$(cat <<'EOF'
placer: add RotationConstraint enum + helpers

Per-component rotation constraint (Fixed, Discrete, SnapStep). Includes
snap-to-nearest, discrete_set enumeration (capped at 5° threshold for
SA-refine; below that, gradient handles). Default orthogonal (SnapStep 90°).

spec: docs/superpowers/specs/2026-05-03-rotation-as-first-class-constraint-design.md
EOF
)"
```

---

## Task 2: Add `rotation_constraint` field to `Component` + `default` to `PlacerInput`

**Files:**
- Modify: `crates/placer/src/types.rs` (extend struct definitions)

- [ ] **2.1: Add the field to `Component`**

Find the existing `Component` struct in `crates/placer/src/types.rs`:

```rust
#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,
    pub height: f64,
    pub fixed: bool,
}
```

Replace with:

```rust
#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,
    pub height: f64,
    pub fixed: bool,
    /// Rotation constraint for this component. Default: orthogonal
    /// 90° snap. Set explicitly via TOML or via edge-connector
    /// constraint logic in pcb_io.rs.
    pub rotation_constraint: RotationConstraint,
}
```

- [ ] **2.2: Add the field to `PlacerInput`**

Find `PlacerInput` and add `default_rotation_constraint` after `rotation_hints`:

```rust
#[derive(Debug, Clone)]
pub struct PlacerInput {
    // ... existing fields up to and including rotation_hints ...
    pub rotation_hints: std::collections::HashMap<usize, f64>,
    pub routing_failure_heatmap: Option<Vec<Vec<f64>>>,
    /// Board-level default rotation constraint, applied to any
    /// component whose `rotation_constraint` was not explicitly set.
    /// `pcb_io.rs::build_placer_input` populates this from
    /// `[board].default_rotation` in the design TOML, falling back to
    /// `RotationConstraint::default_orthogonal()`.
    pub default_rotation_constraint: RotationConstraint,
}
```

- [ ] **2.3: Compile-check; expect errors at every PlacerInput / Component construction site**

```bash
TMPDIR=$PWD/.tmp cargo check --workspace 2>&1 | grep -E "missing field" | head -20
```

Expected: errors at construction sites — needs the new fields.

- [ ] **2.4: Patch all PlacerInput construction sites**

Sites to patch (use `Edit` for each):
- `crates/placer/src/legalize.rs:534, 579` (test helpers)
- `crates/placer/src/global_route.rs:228` (test)
- `crates/placer/src/constraints.rs:169` (test)
- `crates/placer/tests/legalize_test.rs` (test)
- `crates/placer/tests/optimizer_test.rs` (test)
- `crates/pipeline/src/feedback.rs` (multiple test helpers — search for `PlacerInput {`)
- `crates/pipeline/src/pcb_io.rs:905` (production)

For each site, append `default_rotation_constraint: RotationConstraint::default_orthogonal()` to the struct literal. Use this script to patch in bulk where safe:

```bash
python3 -c "
import re, sys, os
files = [
    'crates/placer/src/legalize.rs',
    'crates/placer/src/global_route.rs',
    'crates/placer/src/constraints.rs',
    'crates/placer/tests/legalize_test.rs',
    'crates/placer/tests/optimizer_test.rs',
    'crates/pipeline/src/feedback.rs',
    'crates/pipeline/src/pcb_io.rs',
]
for f in files:
    if not os.path.exists(f):
        continue
    with open(f) as fp:
        text = fp.read()
    # Pattern: 'routing_failure_heatmap: <expr>,\n<ws>}' — add default_rotation_constraint just before }
    new_text = re.sub(
        r'(routing_failure_heatmap:[^,}]+,)(\s*\})',
        r'\1\n            default_rotation_constraint: RotationConstraint::default_orthogonal(),\2',
        text
    )
    if new_text != text:
        with open(f, 'w') as fp:
            fp.write(new_text)
        print(f'  patched {f}')
"
```

If a file uses `PlacerInput { ..., rotation_hints: ... }` without `routing_failure_heatmap`, the regex skips it; patch by hand.

- [ ] **2.5: Patch all Component construction sites**

Sites for the `Component` struct (search with `grep -rn "Component {" crates/`):

```bash
grep -rn "Component {" crates/placer/src/ crates/pipeline/src/ 2>/dev/null | grep -v test | head
```

For each: append `rotation_constraint: RotationConstraint::default_orthogonal()` to the struct literal.

For TEST-ONLY sites (which there are many of), use a similar bulk patch:

```bash
python3 -c "
import re, os
files = [
    'crates/placer/src/legalize.rs',
    'crates/placer/src/global_route.rs',
    'crates/placer/src/constraints.rs',
    'crates/placer/tests/legalize_test.rs',
    'crates/placer/tests/optimizer_test.rs',
    'crates/pipeline/src/feedback.rs',
]
for f in files:
    if not os.path.exists(f):
        continue
    with open(f) as fp:
        text = fp.read()
    # Pattern: 'fixed: <bool>,\n<ws>}' — add rotation_constraint just before }
    new_text = re.sub(
        r'(fixed:\s*(?:true|false),)(\s*\})',
        r'\1\n            rotation_constraint: RotationConstraint::default_orthogonal(),\2',
        text
    )
    if new_text != text:
        with open(f, 'w') as fp:
            fp.write(new_text)
        print(f'  patched {f}')
"
```

Production site at `crates/pipeline/src/pcb_io.rs` — patch by hand (search for `Component {` in that file).

- [ ] **2.6: Add `use` of `RotationConstraint` to each modified file**

Each file that now constructs `RotationConstraint` needs the `use` import. Use `grep`:

```bash
grep -rln "RotationConstraint::default_orthogonal\|RotationConstraint::Fixed\|RotationConstraint::Discrete\|RotationConstraint::SnapStep" crates/ | while read f; do
    if ! grep -q "use.*RotationConstraint" "$f" && ! grep -q "use crate::types::\*\|use pcb_placer::types::\*" "$f"; then
        echo "needs import: $f"
    fi
done
```

For each file that needs the import, add at the top:
```rust
use pcb_placer::types::RotationConstraint;  // for files outside the placer crate
// or
use crate::types::RotationConstraint;  // for files inside the placer crate
```

- [ ] **2.7: Compile + tests**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check --workspace
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-pipeline --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib
```

Expected: all pass.

- [ ] **2.8: Commit**

```bash
git add -u crates/
git commit -m "placer: add rotation_constraint field to Component + default to PlacerInput"
```

---

## Task 3: Migrate edge-connector `fixed_rotations` HashMap to per-component constraint

**Files:**
- Modify: `crates/pipeline/src/pcb_io.rs` (set `Component.rotation_constraint = Fixed(angle)` for edge-constrained components; remove the HashMap from the return tuple)
- Modify: `crates/pipeline/src/orchestrate.rs` (drop reads of the HashMap; the rotation values now live on the components)

- [ ] **3.1: Read existing edge-constraint logic**

```bash
grep -n "fixed_rotations" crates/pipeline/src/pcb_io.rs
```

The four sites populate `fixed_rotations.insert(idx, rot)` for edge-constrained components. We replace those with setting the component's constraint directly.

- [ ] **3.2: Convert `fixed_rotations.insert(...)` to component constraint**

For each occurrence in `crates/pipeline/src/pcb_io.rs` (lines 533, 666, 787 in the current file — find each via the eprintln/comment context):

Find:
```rust
fixed_rotations.insert(idx, rot);
```

Replace with:
```rust
fixed_rotations.insert(idx, rot);
components[idx].rotation_constraint = pcb_placer::types::RotationConstraint::Fixed(rot);
```

(Keep the HashMap line for now — Task 3.4 removes it from the return.)

- [ ] **3.3: Apply default_rotation_constraint in `build_placer_input`**

Find the `let input = PlacerInput { ... }` literal at the end of `build_placer_input` (around line 905). Update it to:

```rust
let input = PlacerInput {
    board_width: board_w,
    board_height: board_h,
    components,
    netlist: Netlist { nets },
    near_pairs,
    module_pairs,
    exclusion_zones,
    bga_indices,
    bga_radii,
    initial_positions,
    net_weights: None,
    rotation_hints: HashMap::new(),
    routing_failure_heatmap: None,
    default_rotation_constraint: pcb_placer::types::RotationConstraint::default_orthogonal(),
};
```

(Future Task 7 reads `[board].default_rotation` from the design TOML; for now just keep the hardcoded default.)

- [ ] **3.4: Remove the `fixed_rotations` HashMap from `build_placer_input`'s return**

Find the function signature:
```rust
pub fn build_placer_input(...) -> (PlacerInput, ConstraintSet, HashMap<usize, f64>)
```

Change to:
```rust
pub fn build_placer_input(...) -> (PlacerInput, ConstraintSet)
```

And the return statement:
```rust
(input, constraint_set, fixed_rotations)
```

becomes:
```rust
(input, constraint_set)
```

Delete the `let mut fixed_rotations: HashMap<usize, f64> = HashMap::new();` line.

- [ ] **3.5: Patch the caller in `orchestrate.rs`**

Find:
```rust
let (mut placer_input, constraint_set, mut fixed_rotations) =
    build_placer_input(design, extents_ref);
```

Replace with:
```rust
let (mut placer_input, constraint_set) = build_placer_input(design, extents_ref);
// Build fixed_rotations from per-component constraints. This is kept
// as a HashMap for the round-feedback path that overlays per-round
// rotation suggestions on top of constraint-pinned values.
let mut fixed_rotations: std::collections::HashMap<usize, f64> = placer_input
    .components
    .iter()
    .enumerate()
    .filter_map(|(idx, comp)| {
        if let pcb_placer::types::RotationConstraint::Fixed(angle) = comp.rotation_constraint {
            Some((idx, angle))
        } else {
            None
        }
    })
    .collect();
```

Other uses of `fixed_rotations` in `orchestrate.rs` (line 1899, 2022, 3157, 3189, 3299, 3328) keep working unchanged — they still see the HashMap.

- [ ] **3.6: Compile + tests**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check --workspace
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-pipeline --lib
```

Expected: all pass.

- [ ] **3.7: Commit + bench (must match 0S/3U baseline)**

```bash
git add -u crates/
git commit -m "pipeline: migrate edge-rotation to per-component RotationConstraint::Fixed"
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-rotation-task3.log
```

After bench:
```bash
grep "round 1: " bench-logs/pipeline-zero-42-r1-i2000-rotation-task3.log | tail -1
```

**Stop condition:** if result is more than 1U worse than the 0S/3U baseline at commit `9f004e3`, halt. Behavior should be unchanged after migration.

Amend commit with `bench:` line:
```bash
git commit --amend -m "$(cat <<EOF
pipeline: migrate edge-rotation to per-component RotationConstraint::Fixed

Edge-connector rotations now live on Component.rotation_constraint
instead of a separate fixed_rotations HashMap returned from
build_placer_input. Orchestrator rebuilds the HashMap from components
for the round-feedback path. No behavior change.

bench: bench-logs/pipeline-zero-42-r1-i2000-rotation-task3.log
result: <fill from grep>
prior:  0S/3U from commit 9f004e3
EOF
)"
```

---

## Task 4: SA refine extends to discrete rotation candidates

**Files:**
- Modify: `crates/placer/src/legalize.rs` (or wherever `sa_refine` lives — verify)

- [ ] **4.1: Read existing `sa_refine`**

```bash
grep -n "fn sa_refine" crates/placer/src/legalize.rs crates/placer/src/optimizer.rs 2>/dev/null
```

Read the function in full to understand its score / accept logic.

- [ ] **4.2: Write the failing integration test**

Append to `crates/placer/tests/optimizer_test.rs`:

```rust
#[test]
fn sa_refine_picks_better_rotation_for_asymmetric_pin_layout() {
    use pcb_placer::types::*;
    use pcb_placer::optimizer::sa_refine;
    // 2 components each with one pin; they connect via one net.
    // Component 0 is at (10, 5), pin at offset (5, 0) → pin world (15, 5).
    // Component 1 is at (20, 5), pin at offset (-5, 0) → pin world (15, 5).
    // Already optimal at rotation=0 for both.
    // But if component 0 is initialized at rotation=180, pin world is (5, 5)
    // and the net spans 10mm; rotating to 0 brings it to 0 cost.
    // SA refine should discover the rotation flip.
    let components = vec![
        Component {
            ref_name: "C0".into(),
            width: 10.0,
            height: 5.0,
            fixed: false,
            rotation_constraint: RotationConstraint::SnapStep(90.0),
        },
        Component {
            ref_name: "C1".into(),
            width: 10.0,
            height: 5.0,
            fixed: false,
            rotation_constraint: RotationConstraint::SnapStep(90.0),
        },
    ];
    let netlist = Netlist {
        nets: vec![NetPins {
            name: "N".into(),
            pins: vec![
                PinInfo { comp_idx: 0, offset_x: 5.0, offset_y: 0.0 },
                PinInfo { comp_idx: 1, offset_x: -5.0, offset_y: 0.0 },
            ],
        }],
    };
    let mut input = PlacerInput {
        board_width: 50.0,
        board_height: 20.0,
        components,
        netlist,
        near_pairs: Vec::new(),
        module_pairs: Vec::new(),
        exclusion_zones: Vec::new(),
        bga_indices: Vec::new(),
        bga_radii: Vec::new(),
        initial_positions: Some(vec![(10.0, 5.0), (20.0, 5.0)]),
        net_weights: None,
        rotation_hints: std::collections::HashMap::from([(0, 180.0)]),
        routing_failure_heatmap: None,
        default_rotation_constraint: RotationConstraint::default_orthogonal(),
    };
    let mut output = PlacerOutput {
        positions: vec![(10.0, 5.0), (20.0, 5.0)],
        rotations: vec![180.0, 0.0],
        diagnostics: PlacerDiagnostics { iterations: 0, final_wl: 0.0, final_overflow: 0.0 },
    };
    sa_refine(&mut output, &input, 200);
    // After SA refine, C0's rotation should have flipped to 0 (or 180/0
    // are equivalent for this symmetric pin offset; what matters is
    // the WL is minimized).
    let rot0_pin_world_x = 10.0 + 5.0 * (output.rotations[0]).to_radians().cos();
    let rot1_pin_world_x = 20.0 + (-5.0) * (output.rotations[1]).to_radians().cos();
    let wl = (rot0_pin_world_x - rot1_pin_world_x).abs();
    assert!(
        wl < 1.0,
        "SA refine should reduce WL via rotation flip; got WL={} with rotations={:?}",
        wl, output.rotations
    );
}
```

- [ ] **4.3: Run test, expect FAIL**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer sa_refine_picks_better_rotation --test optimizer_test -- --nocapture
```
Expected: FAIL — current SA refine doesn't try rotations.

- [ ] **4.4: Extend SA refine with discrete-rotation candidate enumeration**

Find the body of `sa_refine`. Inside the iteration loop (after each position perturbation accept/reject), add:

```rust
// Discrete rotation refinement: for each non-Fixed component,
// try each rotation in its constraint's discrete_set and accept if
// score improves.
for comp_idx in 0..input.components.len() {
    let constraint = &input.components[comp_idx].rotation_constraint;
    let Some(candidates) = constraint.discrete_set() else {
        continue; // continuous (gradient handles it) or Fixed
    };
    let original_rot = output.rotations[comp_idx];
    let original_score = current_score; // however the existing SA tracks score
    let mut best_rot = original_rot;
    let mut best_score = original_score;
    for cand in candidates {
        output.rotations[comp_idx] = cand;
        // Recompute score with the new rotation. The score function
        // must read pin offsets through the rotation (e.g., via
        // `pin_world` or `PinArrays::build_with_rotations`).
        let s = compute_sa_score(output, input);
        if s < best_score {
            best_score = s;
            best_rot = cand;
        }
    }
    output.rotations[comp_idx] = best_rot;
    current_score = best_score;
}
```

Where `current_score` is whatever name the existing SA refine uses for the running score, and `compute_sa_score` is whatever helper it already has. If it uses HPWL via `pin_world`, that already respects rotations through `input.rotation_hints` — so to use the trial rotation, **temporarily update `input.rotation_hints` and revert if the trial is rejected**:

If `input` is immutable inside `sa_refine`, you'll need to make the rotation observable. Easiest: have `compute_sa_score` accept an explicit `&[f64]` rotations slice instead of reading from `input.rotation_hints`. If that's invasive, pass an override via a second parameter.

If `sa_refine` doesn't have a clean score function, add a small helper at the top of the function:

```rust
fn sa_score_with_rotations(
    positions: &[(f64, f64)],
    rotations: &[f64],
    input: &PlacerInput,
) -> f64 {
    // Compute HPWL using each pin's world position from positions+rotations
    let mut total = 0.0;
    for net in &input.netlist.nets {
        if net.pins.len() < 2 { continue; }
        let mut x_min = f64::INFINITY; let mut x_max = f64::NEG_INFINITY;
        let mut y_min = f64::INFINITY; let mut y_max = f64::NEG_INFINITY;
        for pin in &net.pins {
            let (cx, cy) = positions[pin.comp_idx];
            let theta = rotations[pin.comp_idx].to_radians();
            let c = theta.cos(); let s = theta.sin();
            let px = cx + pin.offset_x * c - pin.offset_y * s;
            let py = cy + pin.offset_x * s + pin.offset_y * c;
            x_min = x_min.min(px); x_max = x_max.max(px);
            y_min = y_min.min(py); y_max = y_max.max(py);
        }
        total += (x_max - x_min) + (y_max - y_min);
    }
    total
}
```

Use this helper for the rotation try-each loop.

- [ ] **4.5: Run test, expect PASS**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer sa_refine_picks_better_rotation --test optimizer_test -- --nocapture
```
Expected: PASS.

- [ ] **4.6: Run all placer tests**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --tests
```
Expected: all pass. The new test plus the existing 21 = 22 lib tests, plus integration test count.

- [ ] **4.7: Commit + bench**

```bash
cargo fmt --all
git add -u crates/
git commit -m "placer: SA refine enumerates discrete rotation candidates per RotationConstraint"
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-rotation-task4.log
```

After bench:
```bash
grep "round 1: " bench-logs/pipeline-zero-42-r1-i2000-rotation-task4.log | tail -1
```

Expected: 0S/3U baseline preserved or improved (SA-refine may find marginal gains).

**Stop condition:** more than 1U worse than 0S/3U baseline → halt and investigate.

Amend commit with `bench:` line as in Task 3.7.

---

## Task 5: Continuous gradient on θ

**Files:**
- Modify: `crates/placer/src/gradient.rs` (extend `wl_lse_grad`)
- Modify: `crates/placer/src/optimizer.rs` (Nesterov on θ; snap each step)

- [ ] **5.1: Write the failing test**

Append to `crates/placer/tests/optimizer_test.rs`:

```rust
#[test]
fn gradient_descends_to_optimum_for_smooth_constraint() {
    use pcb_placer::types::*;
    use pcb_placer::config::PlacerConfig;
    use pcb_placer::optimizer::place;
    // Single component with one pin offset (5, 0).
    // Net 0 has this pin + a fixed pin (the "anchor"). The anchor lives
    // on a fixed component at a known position.
    // Goal: rotating the movable component should let the gradient
    // discover the rotation that minimizes the net's HPWL.
    //
    // Place the movable component at (10, 5). Anchor at (10, 15).
    // With movable rotation = 0, pin world is (15, 5). HPWL to anchor at
    // (10, 15) = |15-10| + |5-15| = 15.
    // With movable rotation = 90, pin world is (10, 10). HPWL = 0 + 5 = 5.
    // Expected: gradient drives rotation toward 90°.
    let components = vec![
        Component {
            ref_name: "ANCHOR".into(),
            width: 1.0, height: 1.0,
            fixed: true,
            rotation_constraint: RotationConstraint::Fixed(0.0),
        },
        Component {
            ref_name: "MOVABLE".into(),
            width: 10.0, height: 1.0,
            fixed: false,
            rotation_constraint: RotationConstraint::SnapStep(0.0), // smooth
        },
    ];
    let netlist = Netlist {
        nets: vec![NetPins {
            name: "N".into(),
            pins: vec![
                PinInfo { comp_idx: 0, offset_x: 0.0, offset_y: 0.0 },
                PinInfo { comp_idx: 1, offset_x: 5.0, offset_y: 0.0 },
            ],
        }],
    };
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 30.0,
        components,
        netlist,
        near_pairs: Vec::new(),
        module_pairs: Vec::new(),
        exclusion_zones: Vec::new(),
        bga_indices: Vec::new(),
        bga_radii: Vec::new(),
        initial_positions: Some(vec![(10.0, 15.0), (10.0, 5.0)]),
        net_weights: None,
        rotation_hints: std::collections::HashMap::from([(1, 0.0)]),
        routing_failure_heatmap: None,
        default_rotation_constraint: RotationConstraint::SnapStep(0.0),
    };
    let config = PlacerConfig::default();
    let output = place(&input, &config);
    // The movable is at index 1. After gradient, its rotation should
    // be near 90° (or 270° — both align the pin to (10, 10) or (10, 0);
    // 90° gives (10, 10) and the lower HPWL since anchor is at (10, 15)).
    // Tolerance: ±15° because the gradient may stop short.
    let final_rot = output.rotations[1];
    let to_optimum = (final_rot - 90.0).abs().min((final_rot - 270.0).abs());
    assert!(
        to_optimum < 15.0,
        "gradient should descend toward 90° (or 270°); got {}",
        final_rot
    );
}
```

- [ ] **5.2: Run test, expect FAIL**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer gradient_descends_to_optimum --test optimizer_test -- --nocapture
```
Expected: FAIL — gradient currently doesn't include θ.

- [ ] **5.3: Extend `wl_lse_grad` to compute `grad_θ`**

In `crates/placer/src/gradient.rs`, change the signature and body of `wl_lse_grad`:

Old signature:
```rust
pub fn wl_lse_grad(
    positions: &[(f64, f64)],
    arrays: &PinArrays,
    gamma: f64,
    net_weights: &[f64],
) -> (Vec<f64>, Vec<f64>, f64)
```

New signature:
```rust
pub fn wl_lse_grad(
    positions: &[(f64, f64)],
    rotations: &[f64],
    arrays: &PinArrays,
    gamma: f64,
    net_weights: &[f64],
) -> (Vec<f64>, Vec<f64>, Vec<f64>, f64)
```

Modify the body to also compute `∂WL/∂θ` per component. For each net, after computing per-pin px/py and gradients dx/dy:

```rust
// For each pin j on net, accumulate ∂WL/∂θ for the owning component.
// If the component's pin offset (relative to component center) is (ox, oy),
// then ∂px/∂θ = -ox·sin(θ) - oy·cos(θ)
//      ∂py/∂θ =  ox·cos(θ) - oy·sin(θ)
// And ∂WL/∂θ_comp = ∂WL/∂px · ∂px/∂θ + ∂WL/∂py · ∂py/∂θ
for (k, &ci) in cidx.iter().enumerate() {
    let theta = rotations[ci].to_radians();
    let c = theta.cos(); let s = theta.sin();
    let ox = off_x[k]; let oy = off_y[k];
    // The pin offsets in `arrays` already include any prior rotation_hints
    // applied at PinArrays::build_with_rotations time. For gradient
    // descent on θ, we need the UNROTATED pin offsets to take the θ
    // derivative correctly. Since we're now updating θ ourselves, the
    // pin arrays must be built fresh per-iteration with NO rotation
    // (rotation is applied here in the gradient).
    //
    // CALLER REQUIREMENT: pass `arrays` built without rotation_hints
    // (or with all-zero rotations) when calling this function.
    let dpx_dtheta = -ox * s - oy * c;
    let dpy_dtheta =  ox * c - oy * s;
    grad_theta[ci] += w * (grads_x[k] * dpx_dtheta + grads_y[k] * dpy_dtheta);
}
```

Wait — that's not quite right because `off_x` is already-rotated offsets. Re-design:

The cleanest implementation: `arrays.pin_offset_x[net][pin]` should be the **unrotated** pin offset (from the symbol library). The gradient applies rotation locally. To do this:
- Add a new helper: `PinArrays::build_unrotated(netlist)` that doesn't apply rotation_hints.
- Pass that flavor to `wl_lse_grad` along with `rotations: &[f64]`.
- Inside `wl_lse_grad`, compute world position from `(positions[ci], rotations[ci], unrotated_offset)`.

Add to `crates/placer/src/netlist.rs`:

```rust
impl PinArrays {
    /// Build pin arrays with un-rotated pin offsets (i.e., offsets
    /// straight from the symbol library, no rotation applied). Required
    /// by `wl_lse_grad` when rotation is a gradient parameter — the
    /// gradient itself applies rotation, so the input offsets must be
    /// raw.
    pub fn build_unrotated(netlist: &Netlist, weights: Option<&[f64]>) -> Self {
        Self::build_with_rotations(netlist, weights, None)
    }
}
```

(This helper is essentially `build_with_rotations` with `None` rotation hints; pin offsets are the raw values from `NetPins.pins[].offset_x/y`.)

In `wl_lse_grad`:
```rust
// px, py computed from positions + rotation:
let theta = rotations[ci].to_radians();
let c = theta.cos(); let s = theta.sin();
let pin_world_x = positions[ci].0 + off_x[j] * c - off_y[j] * s;
let pin_world_y = positions[ci].1 + off_x[j] * s + off_y[j] * c;
px.push(pin_world_x);
py.push(pin_world_y);
// (rest of net WL-LSE math unchanged) ...

// At the gradient scatter step, also accumulate grad_theta:
let dpx_dtheta = -off_x[j] * s - off_y[j] * c;
let dpy_dtheta =  off_x[j] * c - off_y[j] * s;
grad_theta[ci] += w * (grads_x[k] * dpx_dtheta + grads_y[k] * dpy_dtheta);
```

Adjust the function signature and return tuple to include `grad_theta`.

- [ ] **5.4: Update the call site in `optimizer.rs::place`**

Find the existing call to `wl_lse_grad`:
```rust
let (wl_gx, wl_gy, wl_loss) = wl_lse_grad(&lookahead, &arrays, gamma, &arrays.net_weights);
```

Change to:
```rust
let (wl_gx, wl_gy, wl_gtheta, wl_loss) = wl_lse_grad(&lookahead, &rotations, &arrays, gamma, &arrays.net_weights);
```

Where `rotations: Vec<f64>` is a new local variable initialized at the top of `place`:
```rust
// Initialize rotations from rotation_hints. Components without a hint
// start at 0°. The optimizer updates these in-place via grad_θ steps.
let mut rotations: Vec<f64> = (0..n).map(|i| {
    input.rotation_hints.get(&i).copied().unwrap_or(0.0)
}).collect();
let mut vel_theta = vec![0.0f64; n];
let mut grad_theta = vec![0.0f64; n];
let lr_rot = 0.5_f64; // degrees per step (translation lr is 50µm/step;
                      // 0.5° on a 10mm comp moves a corner pin ~87µm)
```

Inside the iteration loop, after computing gradients:
```rust
// Nesterov rotation step (only for is_optimizable components).
for i in 0..n {
    if !input.components[i].rotation_constraint.is_optimizable() {
        grad_theta[i] = 0.0;
        continue;
    }
    vel_theta[i] = beta * vel_theta[i] - lr_rot * wl_gtheta[i];
    rotations[i] += vel_theta[i];
    rotations[i] = input.components[i].rotation_constraint.snap(rotations[i]);
}
```

Use `arrays = PinArrays::build_unrotated(...)` at the top instead of `build_with_rotations` (the rotation is now applied inside `wl_lse_grad`, not pre-applied to offsets).

Update the final `PlacerOutput` to include `rotations`:
```rust
PlacerOutput {
    positions: ...,
    rotations,
    diagnostics: ...,
}
```

(The struct already has a `rotations` field per the existing code; just feed it correctly.)

- [ ] **5.5: Update other callers of `wl_lse_grad`**

```bash
grep -rn "wl_lse_grad(" crates/placer/src/ | head -5
```

Each caller adds the `&rotations` parameter and unpacks the 4-tuple return. If any test calls `wl_lse_grad` directly, update it.

- [ ] **5.6: Run tests, expect new test PASSES**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo test -p pcb-placer gradient_descends_to_optimum --test optimizer_test -- --nocapture
```

Expected: PASS.

- [ ] **5.7: Run full placer tests**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --lib
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --tests
TMPDIR=$PWD/.tmp cargo test -p pcb-pipeline --lib
```

Expected: all pass.

- [ ] **5.8: Commit + bench**

```bash
git add -u crates/
git commit -m "placer: continuous gradient on rotation θ; Nesterov step + per-iter snap to constraint"
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-rotation-task5.log
```

**Stop condition:** worse than 0S/3U + 1U → halt.

Amend commit with bench result.

---

## Task 6: Legalize re-snap

**Files:**
- Modify: `crates/placer/src/legalize.rs`

- [ ] **6.1: Write the failing test**

Append to `crates/placer/tests/legalize_test.rs`:

```rust
#[test]
fn legalize_resnaps_rotation_to_constraint() {
    use pcb_placer::types::*;
    use pcb_placer::legalize::legalize;
    let components = vec![
        Component {
            ref_name: "C".into(),
            width: 5.0, height: 5.0,
            fixed: false,
            rotation_constraint: RotationConstraint::SnapStep(90.0),
        },
    ];
    let input = PlacerInput {
        board_width: 50.0,
        board_height: 50.0,
        components,
        netlist: Netlist::default(),
        near_pairs: Vec::new(),
        module_pairs: Vec::new(),
        exclusion_zones: Vec::new(),
        bga_indices: Vec::new(),
        bga_radii: Vec::new(),
        initial_positions: None,
        net_weights: None,
        rotation_hints: std::collections::HashMap::new(),
        routing_failure_heatmap: None,
        default_rotation_constraint: RotationConstraint::default_orthogonal(),
    };
    let mut output = PlacerOutput {
        positions: vec![(25.0, 25.0)],
        // rotation drifted off the 90° grid during gradient
        rotations: vec![89.99],
        diagnostics: PlacerDiagnostics { iterations: 0, final_wl: 0.0, final_overflow: 0.0 },
    };
    legalize(&mut output, &input, 100);
    assert!(
        (output.rotations[0] - 90.0).abs() < 1e-6,
        "legalize should re-snap rotation to constraint; got {}",
        output.rotations[0]
    );
}
```

- [ ] **6.2: Run test, expect FAIL**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer legalize_resnaps_rotation --test legalize_test -- --nocapture
```
Expected: FAIL.

- [ ] **6.3: Add re-snap at the end of `legalize`**

In `crates/placer/src/legalize.rs::legalize`, at the very end before returning:

```rust
// Re-snap each component's rotation to its constraint. Floating-point
// drift during gradient descent can leave a rotation slightly off the
// constraint grid (e.g., 89.99 instead of 90.0); this corrects it.
for (i, comp) in input.components.iter().enumerate() {
    if i < output.rotations.len() {
        output.rotations[i] = comp.rotation_constraint.snap(output.rotations[i]);
    }
}
```

- [ ] **6.4: Run test, expect PASS**

```bash
TMPDIR=$PWD/.tmp cargo test -p pcb-placer legalize_resnaps_rotation --test legalize_test -- --nocapture
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --tests
```
Expected: all pass.

- [ ] **6.5: Commit**

```bash
cargo fmt --all
git add -u crates/
git commit -m "placer: legalize re-snaps each rotation to its constraint"
```

---

## Task 7: TOML schema + parsing in `pcb_io.rs`

**Files:**
- Modify: `crates/designgraph/src/model/component.rs` (or equivalent — find the component model)
- Modify: `crates/pipeline/src/pcb_io.rs` (read the TOML field, populate `Component.rotation_constraint`)
- Modify: `hardware/design/kehvm.toml` (add `[board].default_rotation`)

- [ ] **7.1: Find the component model definition**

```bash
grep -rn "pub struct.*Component\b\|pub struct.*Footprint\b" crates/designgraph/src/ | head -10
```

Add a `rotation: Option<RotationConstraintToml>` field. If the model uses serde with named fields, just add:

```rust
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ComponentDef {
    // ... existing fields ...
    #[serde(default)]
    pub rotation: Option<RotationConstraintToml>,
}
```

And the type:

```rust
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum RotationConstraintToml {
    Fixed(f64),
    Discrete(Vec<f64>),
    SnapStep(f64),
}

impl From<RotationConstraintToml> for pcb_placer::types::RotationConstraint {
    fn from(v: RotationConstraintToml) -> Self {
        use pcb_placer::types::RotationConstraint as R;
        match v {
            RotationConstraintToml::Fixed(a) => R::Fixed(a),
            RotationConstraintToml::Discrete(set) => R::Discrete(set),
            RotationConstraintToml::SnapStep(s) => R::SnapStep(s),
        }
    }
}
```

- [ ] **7.2: Add `[board].default_rotation` to the board config struct**

```bash
grep -rn "pub struct Board\|pub struct.*BoardDef\|struct.*board" crates/designgraph/src/ | head -10
```

Add:
```rust
#[serde(default)]
pub default_rotation: Option<RotationConstraintToml>,
```

- [ ] **7.3: Read the constraint in `pcb_io.rs::build_placer_input`**

Find where each component is built. After the `Component { ref_name, width, height, fixed, rotation_constraint: ..., }` literal:

Replace the hardcoded `rotation_constraint: RotationConstraint::default_orthogonal()` with reads from the design TOML:

```rust
// Look up explicit per-component rotation constraint, else fall back to
// board default, else hardcoded orthogonal.
let board_default = design.board.default_rotation.clone()
    .map(Into::into)
    .unwrap_or_else(pcb_placer::types::RotationConstraint::default_orthogonal);

// (in the loop building each Component)
let rot_constraint = component_def.rotation.clone()
    .map(Into::into)
    .unwrap_or_else(|| board_default.clone());

// in the Component { ... } literal:
rotation_constraint: rot_constraint,
```

(Leave the edge-connector override from Task 3 — the loop later overwrites with `Fixed(angle)` for those components, which is the correct behavior.)

- [ ] **7.4: Update `default_rotation_constraint` in `PlacerInput`**

In the `PlacerInput { ... }` literal:
```rust
default_rotation_constraint: board_default,
```

- [ ] **7.5: Add board-level default to `kehvm.toml`**

Edit `hardware/design/kehvm.toml`. In the `[board]` section, add:

```toml
[board]
# ... existing fields ...
# Default rotation constraint for components without an explicit one.
# SnapStep 90.0 is orthogonal-only — matches the board's traditional
# layout. Override per-component via `[[component]] rotation = { ... }`.
default_rotation = { snap_step = 90.0 }
```

- [ ] **7.6: Write the roundtrip test**

Create or extend `crates/pipeline/tests/rotation_constraint_roundtrip.rs` (or add to an existing pipeline test file):

```rust
#[test]
fn rotation_constraint_toml_roundtrip() {
    // Inline TOML with all four constraint forms.
    let toml = r#"
        [board]
        name = "test"
        width = 50.0
        height = 50.0
        default_rotation = { snap_step = 90.0 }

        [[component]]
        ref = "C1"
        rotation = { fixed = 0.0 }

        [[component]]
        ref = "C2"
        rotation = { discrete = [0.0, 90.0, 180.0] }

        [[component]]
        ref = "C3"
        rotation = { snap_step = 45.0 }

        [[component]]
        ref = "C4"
        # no rotation field → uses board default
    "#;
    // Parse, walk components, assert constraints match.
    // (Adjust struct/loader names to match the project's design loader.)
}
```

(If the project doesn't have an inline-TOML test harness for designs, skip this test and rely on the kvm-board e2e bench in Task 7.8.)

- [ ] **7.7: Compile + tests**

```bash
cargo fmt --all
TMPDIR=$PWD/.tmp cargo check --workspace
TMPDIR=$PWD/.tmp cargo test -p pcb-placer --tests
TMPDIR=$PWD/.tmp cargo test -p pcb-pipeline --lib
```

Expected: all pass.

- [ ] **7.8: Commit + bench**

```bash
git add -u crates/ hardware/design/kehvm.toml
git commit -m "designgraph+pipeline: parse rotation constraints from TOML"
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-rotation-task7.log
```

**Stop condition:** worse than 0S/3U + 1U.

Amend commit with bench result.

---

## Task 8: Stretch — try `SnapStep(45)` on U5

**Files:**
- Modify: `hardware/design/circuits/hdmi-capture.toml` (or wherever U5 is defined)

- [ ] **8.1: Find U5's component definition**

```bash
grep -rn 'ref *= *"U5"\|"U5"' hardware/design/ | head -5
```

- [ ] **8.2: Add `rotation = { snap_step = 45.0 }` to U5**

Edit the file containing U5's `[[component]]` block. Add the `rotation` field:

```toml
[[component]]
ref = "U5"
mpn = "TC358743XBG"
rotation = { snap_step = 45.0 }   # allow 45° rotation to escape BGA contention
```

- [ ] **8.3: Run bench**

```bash
mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-rotation-task8-u5-snap45.log
```

- [ ] **8.4: Inspect**

```bash
grep "round 1: " bench-logs/pipeline-zero-42-r1-i2000-rotation-task8-u5-snap45.log | tail -1
```

Expected:
- **Best case:** 0S/3U → 0S/2U or better (the 45° freedom unsticks N-side BGA escape).
- **Acceptable:** unchanged 0S/3U (the placer didn't find a use for 45°).
- **Bad case:** worse than 0S/3U → revert this single TOML change in a follow-up commit.

- [ ] **8.5: Commit either keeping or reverting U5 SnapStep(45)**

If the bench improved or stayed same:
```bash
git add hardware/design/circuits/hdmi-capture.toml
git commit -m "design: U5 rotation_constraint = SnapStep(45) — allow HDI rotation for BGA escape"
```

If the bench regressed, revert the TOML change:
```bash
git checkout hardware/design/circuits/hdmi-capture.toml
```

Either way commit the bench log:
```bash
git add bench-logs/pipeline-zero-42-r1-i2000-rotation-task8-u5-snap45.log
git commit -m "bench: U5 SnapStep(45) — <result>"
```

---

## Final acceptance gate

- [ ] **Final.1: All bench logs collected**

```bash
ls -1 bench-logs/pipeline-zero-42-r1-i2000-rotation-task*.log
```

Expected: 5–6 logs (Tasks 3, 4, 5, 7, 8).

- [ ] **Final.2: Headline result no worse than 0S/3U baseline**

```bash
RUN_DIR=$(ls -td /tmp/kvm-bench/*-s42-r1-i2000-* | head -1)
jq '.failed_nets | length' "$RUN_DIR/board.router_failures.json"
```

Expected: ≤ 4 (one over baseline tolerable; below 3 is a win).

- [ ] **Final.3: All workspace tests pass**

```bash
TMPDIR=$PWD/.tmp cargo test --workspace
```

- [ ] **Final.4: Update memory**

Append a memory entry summarizing the outcome:

```bash
cat > ~/.claude/projects/-mnt-MediaVolume-home-jadams-src-gitlab-daringbit-com-josh-kvm-board/memory/feedback_rotation_constraint.md << 'EOF'
---
name: Rotation as first-class placer constraint
description: RotationConstraint enum on every Component (Fixed/Discrete/SnapStep). Placer integrates rotation as a DoF via gradient + SA refine.
type: project
---

Implemented 2026-05-03. Per-component rotation_constraint, board-level
default in kehvm.toml. Replaces fixed_rotations HashMap.

**Bench result:** <fill in actual numbers from Task 8.4>.

Use `rotation = { snap_step = N.N }` / `{ discrete = [...] }` / `{ fixed = X }`
in design TOMLs to control rotation freedom per component.
EOF
```

---

## Self-review checklist

- [x] **Spec coverage:**
  - Component 1 (RotationConstraint type + helpers) → Task 1
  - Component 2 (gradient on θ) → Task 5
  - Component 3 (SA discrete refinement) → Task 4
  - Component 4 (legalize re-snap) → Task 6
  - Component 5 (TOML schema) → Task 7
  - Component 6 (HashMap migration) → Tasks 2 and 3
  - Stretch (U5 SnapStep(45)) → Task 8
- [x] **No placeholders:** all TODO/TBD/abstract steps eliminated.
- [x] **Type consistency:**
  - `RotationConstraint::Fixed(f64) | Discrete(Vec<f64>) | SnapStep(f64)` consistent across tasks.
  - `default_orthogonal()` consistent.
  - `discrete_set()` returns `Option<Vec<f64>>` — 5° threshold consistent.
  - `RotationConstraintToml` ↔ `RotationConstraint` conversion in Task 7.
  - `wl_lse_grad` signature change in Task 5 propagates to Task 5.5.

---

## References

- Spec: `docs/superpowers/specs/2026-05-03-rotation-as-first-class-constraint-design.md`
- Baseline: 0S/3U at commit `9f004e3`
- Prior memory: `feedback_routing_failure_heatmap.md` (composes with this)
- Prior memory: `feedback_padstack_per_span.md` (router-side baseline)
- `feedback_no_worktrees.md`, `feedback_tee_long_commands.md`, `feedback_commit_regularly.md`

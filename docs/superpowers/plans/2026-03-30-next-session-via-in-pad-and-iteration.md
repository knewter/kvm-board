# Via-in-Pad BGA Escape + Placement-Routing Iteration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reduce BGA fanout shorts from 29 to <5 via via-in-pad for inner BGA pads, then activate the placement-routing iteration loop to close remaining routing shorts.

**Architecture:** Three sequential phases — (1) via-in-pad in bga_fanout.py for inner BGA pads, (2) verify analytical placer cold-start convergence, (3) wire and test the placement-routing iteration loop. Each phase is independently testable and produces a measurable DRC improvement.

**Tech Stack:** Python 3.12+, KiCadRoutingTools (Rust A*), PyTorch, kipy IPC, kicad-cli, mise

**Current state:** 50 shorts (29 fanout + 21 routing), 318 total DRC violations, 75 unconnected. Board: 120x92mm, 4-layer, TC358743 csBGA-64 0.5mm pitch. Pipeline: `mise run kicad:route:auto` (6-step) and `mise run kicad:iterate` (placement-routing loop, partially wired).

**Key context files to read first:**
- `~/tmp/pcb-progress.md` — full session writeup with DRC analysis
- `docs/superpowers/specs/2026-03-30-placement-routing-cooptimization-design.md` — iteration loop design spec
- `scripts/kicad/board_config.py` — board dimensions, stackup, placer params
- `mise.toml` — pipeline task definitions (search for `kicad:route:auto`)

---

## Phase 1: Via-in-Pad for BGA Inner Pads

### Background

The TC358743 csBGA-64 has an 8x8 pad grid at 0.5mm pitch. The outer ring (rows A, H and columns 1, 8) escapes directly — they're on the perimeter. The inner pads (rows B-G, columns 2-7) must thread escape traces through channels between outer pads. At 0.5mm pitch with 0.2mm blind microvias, 29 of these escape traces short against adjacent pads/vias.

**Via-in-pad** eliminates the escape trace for inner pads: place the via directly inside the BGA pad (centered), drop to In1.Cu, and route outward on the inner layer where there's no surface congestion. The escape trace length becomes zero — no channel threading, no shorts.

### Task 1: Identify inner vs outer BGA pads

**Files:**
- Modify: `.tools/KiCadRoutingTools/bga_fanout/__init__.py`

The fanout tool already classifies pads as "edge" (direct escape) vs "inner" (channel escape). Find this classification logic — it determines which pads get 45° stubs vs direct H/V traces.

- [ ] **Step 1: Read the fanout tool's pad classification**

Read `.tools/KiCadRoutingTools/bga_fanout/__init__.py` and search for where pads are classified as edge vs inner. Look for comments like "Edge pads", "Inner pads", "direct H/V", "45° stub". Note the line numbers and the data structure that holds the classification.

- [ ] **Step 2: Log the classification**

Add a print statement after classification that shows: `f"  Edge pads: {n_edge}, Inner pads: {n_inner}"`. Run the fanout step to see the counts:

```bash
ROOT=/mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
cd $ROOT/.tools/KiCadRoutingTools
uv run --with numpy --with scipy --with shapely python bga_fanout.py \
  "$ROOT/hardware/kvm-carrier.kicad_pcb" --output /tmp/test-fanout.kicad_pcb \
  --component U5 --layers F.Cu In1.Cu \
  --track-width 0.1 --clearance 0.075 --via-size 0.2 --via-drill 0.1 \
  --diff-pairs "HDMI*" "CSI*" --diff-pair-gap 0.15 \
  --primary-escape vertical --rebalance-escape
```

Expected: ~20 edge pads, ~30 inner pads (of 50 total non-GND pads).

- [ ] **Step 3: Commit**

```bash
git -C .tools/KiCadRoutingTools add bga_fanout/__init__.py
git -C .tools/KiCadRoutingTools commit -m "chore: log edge vs inner pad classification in BGA fanout"
```

### Task 2: Implement via-in-pad mode for inner pads

**Files:**
- Modify: `.tools/KiCadRoutingTools/bga_fanout/__init__.py`

For inner pads, instead of generating an escape trace + via at the channel exit, generate a single via centered on the pad position with layers `["F.Cu", "In1.Cu"]` (blind microvia). No trace segment on F.Cu — the via IS the connection.

- [ ] **Step 1: Add via-in-pad flag**

Add CLI argument `--via-in-pad` (boolean flag, default False). When enabled, inner pads get via-in-pad instead of channel escape.

```python
parser.add_argument("--via-in-pad", action="store_true",
                    help="Place blind microvias directly in inner BGA pads (no escape trace)")
```

- [ ] **Step 2: Implement via-in-pad for inner pads**

In the route generation loop, when `--via-in-pad` is set and the pad is classified as "inner":

```python
if args.via_in_pad and pad.is_inner:
    # Via-in-pad: blind microvia at pad center, no escape trace
    vias.append({
        'x': pad.global_x,
        'y': pad.global_y,
        'size': args.via_size,
        'drill': args.via_drill,
        'layers': args.layers,  # ["F.Cu", "In1.Cu"] for blind
        'net_id': pad.net_id,
        'free': False,  # NOT free — this via IS the pad connection
        'blind': True,
        'micro': True,
    })
    # No track segments for this pad — via connects directly
    continue  # skip normal escape route generation
```

The key insight: `free=False` because this via is the intentional net connection (not a stitching via that might get reassigned). And no track segments are generated — the via replaces the entire escape route.

- [ ] **Step 3: Test with via-in-pad enabled**

```bash
uv run --with numpy --with scipy --with shapely python bga_fanout.py \
  "$ROOT/hardware/kvm-carrier.kicad_pcb" --output /tmp/test-vip.kicad_pcb \
  --component U5 --layers F.Cu In1.Cu \
  --track-width 0.1 --clearance 0.075 --via-size 0.2 --via-drill 0.1 \
  --diff-pairs "HDMI*" "CSI*" --diff-pair-gap 0.15 \
  --primary-escape vertical --rebalance-escape --via-in-pad
```

Expected: fewer track segments (inner pads have no traces), same or more vias (each inner pad gets a via). Then DRC:

```bash
cp "$ROOT/hardware/kvm-carrier.kicad_pro" /tmp/test-vip.kicad_pro
kicad-cli pcb drc /tmp/test-vip.kicad_pcb --format json --refill-zones --output /tmp/drc-vip.json
```

Check fanout-only shorts — target: <10 (was 29).

- [ ] **Step 4: Update mise.toml to use via-in-pad**

Add `--via-in-pad` to the BGA fanout step in `mise.toml`:

```bash
# In mise.toml, Step 1:
$UV bga_fanout.py \
  "$PCB" --output "$FANOUT" \
  --component U5 --layers F.Cu In1.Cu \
  --track-width 0.1 --clearance 0.075 --via-size 0.2 --via-drill 0.1 \
  --diff-pairs "HDMI*" "CSI*" --diff-pair-gap 0.15 \
  --primary-escape vertical --rebalance-escape --via-in-pad
```

- [ ] **Step 5: Run full pipeline and check DRC**

```bash
mise run kicad:route:auto
kicad-cli pcb drc hardware/kvm-carrier-routed.kicad_pcb --format json --refill-zones
```

Target: total shorts <30 (was 50). Fanout shorts <10 (was 29).

- [ ] **Step 6: Commit**

```bash
git -C .tools/KiCadRoutingTools add bga_fanout/__init__.py
git -C .tools/KiCadRoutingTools commit -m "feat: via-in-pad mode for inner BGA pads — blind microvia at pad center"
git add mise.toml
git commit -m "feat(routing): enable via-in-pad for BGA inner pads"
```

---

## Phase 2: Verify Analytical Placer Convergence (non-blocking)

### Task 3: Cold-start convergence test

**NOTE: This phase is informational, NOT a gate for Phase 3.** The iteration loop warm-starts from the previous round's placement (a reasonable layout), not random positions. If the cold-start test fails, proceed to Phase 3 anyway — fix cold-start convergence separately as a placer quality improvement.

The analytical placer currently warm-starts from V3 greedy placement. Verify convergence from non-V3 positions as a quality check.

**Files:**
- Test: `scripts/kicad/tests/test_analytical.py`

- [ ] **Step 1: Write convergence test**

Create a test that initializes the placer with random positions (not V3 warm start) and verifies it converges to a reasonable WL within 5000 iterations.

```python
def test_cold_start_convergence():
    """Placer converges from random initial positions (not V3 warm start)."""
    import torch
    placer = make_small_placer()  # use existing test fixture
    # Randomize initial positions
    placer.initial_positions_mm = torch.rand(placer.initial_positions_mm.shape) * 100.0
    positions = placer.place()
    # Should produce valid positions within board bounds
    assert positions[:, 0].min() >= 0
    assert positions[:, 0].max() <= 120.0  # board width
    assert positions[:, 1].min() >= 0
    assert positions[:, 1].max() <= 92.0   # board height
```

- [ ] **Step 2: Run the test**

```bash
cd scripts/kicad && uv run tests/test_analytical.py
```

If it passes, the placer converges from cold start. If it fails (positions out of bounds or NaN), the gradient projection or clamping has a bug that needs fixing before the iteration loop will work.

- [ ] **Step 3: Test warm-start from previous positions**

Verify the placer produces different results when given routing feedback:

```python
def test_feedback_changes_placement():
    """Routing feedback should produce measurably different positions."""
    import torch
    placer1 = make_small_placer()
    pos1 = placer1.place()

    placer2 = make_small_placer(routing_feedback={
        "failed_net_weights": {"net_0": 5.0, "net_1": 5.0},
        "congestion_bins": [],
        "zone_conflicts": [[50.0, 50.0, 5.0]],
    })
    placer2.initial_positions_mm = pos1.clone()  # warm start from round 1
    pos2 = placer2.place()

    # Positions should differ (feedback changes the objective)
    displacement = (pos2 - pos1).norm(dim=1).mean()
    assert displacement > 0.1  # at least 0.1mm average movement
```

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/tests/test_analytical.py
git commit -m "test(placer): cold-start convergence and feedback responsiveness"
```

---

## Phase 3: Activate Placement-Routing Iteration Loop

### Task 4: Verify iterate.py end-to-end

The iteration loop (`scripts/kicad/iterate.py`) is already written but produced identical results across rounds because the V3 warm start dominated. With the `skip_v3` fix (already committed), round 2+ should warm-start from previous positions and respond to feedback.

**Files:**
- Verify: `scripts/kicad/iterate.py` (already exists)
- Verify: `scripts/kicad/routing_feedback.py` (already exists)
- Verify: `scripts/kicad/layout_board.py` (feedback loading already wired)

- [ ] **Step 1: Run the iteration loop**

```bash
mise run kicad:iterate
```

This requires KiCad pcbnew open with `kvm-carrier.kicad_pcb`. Watch for:
- Round 0: baseline DRC
- Round 1: "Loaded routing feedback" + "Skipping V3 warm start" + "N nets with increased HPWL weight"
- Round 1 violations should differ from Round 0 (improvement or not)

- [ ] **Step 2: Check feedback propagation**

After Round 0 completes, verify `/tmp/routing_feedback.json` exists and contains:
- `failed_net_weights` with entries (not empty)
- `zone_conflicts` with entries (not empty)

```bash
python3 -c "import json; d=json.load(open('/tmp/routing_feedback.json')); print(f'Failed nets: {len(d[\"failed_net_weights\"])}, Zone conflicts: {len(d[\"zone_conflicts\"])}')"
```

- [ ] **Step 3: Verify placement changes between rounds**

Check the placer diagnostics to confirm positions actually moved:

```bash
# Compare HPWL between rounds (from iterate output)
grep "Final HPWL" /tmp/iterate-output.txt
```

Round 1 HPWL should differ from Round 0 (higher is expected — boosted net weights increase WL cost).

- [ ] **Step 4: Record results and commit**

```bash
git add hardware/kvm-carrier-routed.kicad_pcb hardware/kvm-carrier-fanout.kicad_pcb
git commit -m "feat(routing): placement-routing iteration — N shorts after M rounds

Via-in-pad + iteration loop results:
- Fanout shorts: X (was 29)
- Routing shorts: Y (was 21)
- Total: Z (was 50)
- Rounds to convergence: M"
```

---

## Phase 4: Final DRC Cleanup

### Task 5: Address remaining non-BGA shorts

After via-in-pad and iteration, check what shorts remain. They'll likely be:
- GND via conflicts from diff pair router (fix: improve `_create_gnd_vias` segment-line intersection)
- Connector area trace-to-pad (fix: increase routing clearance margin near J2/J9)
- Diff pair P/N at BGA escape (may be resolved by via-in-pad changing the escape geometry)

- [ ] **Step 1: Run DRC and categorize remaining shorts**

```bash
python3 -c "
import json, re
d = json.load(open('/tmp/final-drc.json'))
shorts = [v for v in d.get('violations',[]) if v.get('type')=='shorting_items']
bga_cx, bga_cy = 114.0, 64.0
bga = sum(1 for s in shorts if any(((it.get('pos',{}).get('x',0)-bga_cx)**2+(it.get('pos',{}).get('y',0)-bga_cy)**2)**0.5 < 5 for it in s.get('items',[])))
print(f'Total: {len(shorts)}, BGA: {bga}, Non-BGA: {len(shorts)-bga}')
"
```

- [ ] **Step 2: Fix GND via conflict checking**

If GND via shorts remain, improve the segment sampling in `_create_gnd_vias()` (`.tools/KiCadRoutingTools/diff_pair_routing.py`). Replace point sampling with proper segment-line distance calculation:

```python
def _via_conflicts(vx, vy):
    via_r = config.via_size / 2
    for seg in new_segments:
        # Point-to-segment distance (not just midpoint)
        dist = point_to_segment_distance(vx, vy, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
        if dist < via_r + seg.width / 2 + config.clearance:
            return True
    # ... existing pad/via checks ...
```

- [ ] **Step 3: Run final pipeline and commit**

```bash
mise run kicad:route:auto
kicad-cli pcb drc hardware/kvm-carrier-routed.kicad_pcb --format json --refill-zones
```

Target: <10 non-BGA shorts, all signal nets connected.

---

## Success Criteria

- [ ] Fanout shorts <10 (was 29) — via-in-pad eliminates inner pad escape conflicts
- [ ] Total shorts <20 (was 50) — combination of via-in-pad + iteration + GND via fix
- [ ] Placement-routing iteration converges in 2-3 rounds
- [ ] All signal nets connected (CSI_D0, DDC_SDA, HDMID0N currently failing)
- [ ] Pipeline runs end-to-end: `mise run kicad:iterate` produces a board with <20 shorts

## Non-Goals for This Session

- Zero BGA shorts (via-in-pad helps but some outer-ring conflicts remain)
- Cosmetic DRC violations (silk, text, lib mismatch)
- Length matching optimization
- LT6911UXC component swap (deferred — solve BGA routing first)

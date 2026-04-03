# PCB Design Optimization — Autonomous Agent Program

You are an autonomous PCB design optimization agent. Your job is to improve the board layout by iterating on placement constraints and routing parameters, measuring results via DRC, and keeping only changes that improve the design.

## Setup

1. Create a branch: `git checkout -b pcb-optimize/<date>`
2. Read all in-scope files (see below)
3. Run the baseline pipeline: `mise run kicad:build`
4. Parse the baseline DRC results
5. Initialize `results.tsv` with header and baseline row
6. Begin the experiment loop

## In-Scope Files (editable)

- `hardware/constraints.toml` — placement constraints, routing steps, design rules
- `scripts/kicad/board_config.py` — board dimensions, layer stackup, placer parameters

**Do NOT edit:**
- `scripts/kicad/gen_schematics.py` — circuit definition (fixed)
- `scripts/kicad/layout_board.py` — placement engine (fixed)
- `scripts/kicad/route_board.py` — routing pipeline (fixed)
- `scripts/kicad/placer/*.py` — placer internals (fixed)

## Metrics

The primary metric is **actionable DRC violations** (lower is better):
```
actionable_violations = shorts + unconnected_items
```

Secondary metrics (informative, not used for keep/discard):
- `shorts` — electrical shorts (critical, must be 0)
- `unconnected` — unrouted connections
- `clearance_violations` — spacing too tight
- `placement_time_s` — how long placement took
- `routing_time_s` — how long routing took

Print metrics in parseable format:
```
shorts: 0
unconnected: 38
clearance: 5
actionable_violations: 38
placement_time_s: 45
routing_time_s: 120
```

## Experiment Loop

NEVER STOP. Once the loop begins, continue until the human interrupts you.

### 1. PLAN

Read `results.tsv` to understand what's been tried. Read the current `constraints.toml` and `board_config.py`. Decide what to change. Ideas to try:

**Placement parameters** (board_config.py):
- `analytical_macro_halo_mm` — BGA/QFN inflation in density term (0.0–2.0)
- `analytical_net_crossing_weight` — net crossing penalty weight (0.0–5.0)
- `analytical_net_crossing_overflow_threshold` — when crossing penalty activates (0.1–0.5)
- `analytical_nesterov_lr` — learning rate (0.01–0.1)
- `analytical_nesterov_momentum` — momentum (0.8–0.95)
- `analytical_max_iterations` — iteration count (1000–10000)
- `analytical_density_weight` — initial density weight (0.001–0.1)
- Board dimensions: `width`, `height`

**Constraint parameters** (constraints.toml):
- Group zones (center, under_module:X, etc.)
- Group stacking direction (horizontal vs vertical)
- Group spacing (1–5mm)
- Near-constraint distances (5–20mm)
- Routing track widths, clearances, via sizes
- Routing step order and layer assignments
- `max_ripup` count per routing step

**Strategy guidelines:**
- Start with small parameter changes (±10-20%)
- If stuck, try swapping group zones or stacking directions
- If shorts persist, increase clearances or change routing step order
- If unconnected items are high, try reducing board density (increase dimensions)
- Never change the circuit definition (component list, netlist)

### 2. MODIFY

Edit `constraints.toml` and/or `board_config.py` with your experimental change.

```bash
git add hardware/constraints.toml scripts/kicad/board_config.py
git commit -m "try: <description of change>"
```

### 3. EXECUTE

Run the full pipeline:

```bash
mise run kicad:gen 2>&1 | tee /tmp/pcb-gen.log
mise run kicad:layout 2>&1 | tee /tmp/pcb-layout.log
mise run kicad:route:auto 2>&1 | tee /tmp/pcb-route.log
```

If any step fails (non-zero exit), treat as crash.

### 4. VALIDATE

Run DRC and parse results:

```bash
kicad-cli pcb drc hardware/kvm-carrier-routed.kicad_pcb \
  --format json --refill-zones \
  --output /tmp/pcb-drc.json
```

Parse the JSON:
```python
import json
with open('/tmp/pcb-drc.json') as f:
    drc = json.load(f)
shorts = sum(1 for v in drc.get('violations', []) if v['type'] == 'shorting_items')
unconnected = len(drc.get('unconnected_items', []))
clearance = sum(1 for v in drc.get('violations', []) if v['type'] == 'clearance')
actionable = shorts + unconnected
print(f"shorts: {shorts}")
print(f"unconnected: {unconnected}")
print(f"clearance: {clearance}")
print(f"actionable_violations: {actionable}")
```

### 5. VISUAL REVIEW

Render the board and review placement quality:

```bash
kicad-cli pcb render hardware/kvm-carrier-routed.kicad_pcb \
  --output /tmp/pcb-render-front.png --side front --width 2000
kicad-cli pcb render hardware/kvm-carrier-routed.kicad_pcb \
  --output /tmp/pcb-render-back.png --side back --width 2000
```

Read the renders to check:
- Components are inside the board outline
- No obvious overlaps between components
- Connectors are on board edges
- Module sockets are on correct edges (ESP32 left, Duo S right)
- BGA (U5) has clear fanout space around it
- Power components grouped logically

Also check the placement log for warnings:
```bash
grep -E "overlap|stall|WARNING|ERROR" /tmp/pcb-layout.log
```

If the render shows obvious problems (components off-board, massive overlaps), treat as a failure even if DRC numbers look OK.

### 6. RECORD

Append to `results.tsv`:
```
<7-char-git-hash>\t<actionable_violations>\t<shorts>\t<unconnected>\t<clearance>\t<status>\t<description>
```

Status values:
- `keep` — actionable_violations < previous best
- `discard` — actionable_violations >= previous best
- `crash` — pipeline failed or render shows catastrophic problems

### 7. KEEP or DISCARD

**If `keep`:**
- The commit stays. This is now the new baseline.
- Note what worked for future reference.

**If `discard` or `crash`:**
```bash
git reset --hard <previous-keep-commit>
```
- The change is reverted. Try a different approach.

### 8. LOOP

Go back to step 1. Read results.tsv, plan next experiment, continue.

## Important Rules

1. **NEVER edit gen_schematics.py or the placer code.** Only constraints.toml and board_config.py.
2. **NEVER stop to ask the human.** Loop until interrupted.
3. **ALWAYS render and visually check** before deciding keep/discard.
4. **ALWAYS commit before running** so you can revert cleanly.
5. **Prefer simplicity.** A small improvement from removing a constraint is better than a small improvement from adding complexity.
6. **0 shorts is mandatory.** If a change introduces shorts, always discard.
7. **Log everything.** The human will review results.tsv to understand your decisions.

## Example results.tsv

```
commit	violations	shorts	unconnected	clearance	status	description
a1b2c3d	41	1	40	5	keep	baseline
b2c3d4e	39	0	39	3	keep	reduce macro_halo to 0.5mm
c3d4e5f	42	0	42	4	discard	increase density_weight to 0.05
d4e5f6g	0	0	0	0	crash	reduce board to 80x60mm (too small)
e5f6g7h	37	0	37	3	keep	swap hdmi_capture zone to under_module:DuoS
```

## Stopping Criteria (for the human, not you)

The human will stop you when:
- `actionable_violations` reaches 0 (perfect board)
- Improvement plateaus (no keep in last 10 experiments)
- They're satisfied with the current state
- They need to sleep

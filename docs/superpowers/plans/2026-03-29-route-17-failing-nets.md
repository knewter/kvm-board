# Route 17 Failing Nets Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Route the remaining 17 unconnected nets on the KVM carrier board to achieve 100% route completion with clean DRC.

**Architecture:** Six sequential phases — separate non-BGA nets, re-run BGA fanout with vertical escape, route CSI diff pairs, route Ethernet diff pairs, route HDMI control signals, validate. Each phase operates on the output PCB of the previous phase. All work done via CLI tools in `.tools/KiCadRoutingTools/`.

**Tech Stack:** KiCadRoutingTools (Rust A* via PyO3), `bga_fanout.py`, `route_diff.py`, `route.py`, `route_planes.py`, `kicad-cli`

**Working directory for all router commands:** `/mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools`

**Common UV prefix:** `uv run --with numpy --with scipy --with shapely python`

**Board file chain:**
```
hardware/kvm-carrier-fanout.kicad_pcb  (input — 76% routed, BGA fanout applied)
  → hardware/kvm-carrier-phase1.kicad_pcb  (+1V2 zone + filter nets)
  → hardware/kvm-carrier-phase2.kicad_pcb  (BGA re-fanout)
  → hardware/kvm-carrier-phase3.kicad_pcb  (CSI diff pairs)
  → hardware/kvm-carrier-phase4.kicad_pcb  (Ethernet diff pairs)
  → hardware/kvm-carrier-routed.kicad_pcb  (HDMI control + final)
```

---

## Task 1: Create +1V2 Copper Zone via route_planes.py

**Why:** +1V2 is a power net with 4 pads on U5 (C3, C6, F5, F6) plus LDO output pads. It should connect via a copper pour, not trace routing. No +1V2 zone exists yet — only GND (F.Cu, B.Cu, In1.Cu) and +3V3 (In2.Cu).

**Files:**
- Input: `hardware/kvm-carrier-fanout.kicad_pcb`
- Output: `hardware/kvm-carrier-phase1.kicad_pcb`

- [ ] **Step 1: Run route_planes.py to create +1V2 zone on In1.Cu**

`route_planes.py` creates a zone for the named net on the specified plane layer and stitches vias from surface pads down to the plane.

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python route_planes.py \
  "$ROOT/hardware/kvm-carrier-fanout.kicad_pcb" \
  "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb" \
  --nets "+1V2" \
  --plane-layers In1.Cu \
  --layers F.Cu In1.Cu B.Cu \
  --via-size 0.45 --via-drill 0.2 \
  --track-width 0.2 --clearance 0.15 \
  --zone-clearance 0.2 \
  --board-edge-clearance 0.5 \
  --verbose
```

Where `ROOT=/mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board`.

Expected output: Zone created on In1.Cu for +1V2, vias stitched from U5 BGA pads (C3, C6, F5, F6) and LDO output pads down to In1.Cu plane.

**Note:** In1.Cu is currently a GND plane. The +1V2 zone will be carved out of the GND pour with clearance around it. This is acceptable — the +1V2 island is small (covers only U5 area and LDO vicinity) and GND return paths around it remain intact.

- [ ] **Step 2: Verify +1V2 connectivity**

```bash
uv run --with numpy --with scipy --with shapely python route_planes.py \
  "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb" \
  --nets "+1V2" --plane-layers In1.Cu --dry-run --verbose
```

Expected: All +1V2 pads connected (0 unconnected). If any pads are unconnected, check the verbose output for which pads failed and why.

- [ ] **Step 3: Spot-check the output**

Open the PCB in a text editor and verify a zone with net "+1V2" on layer In1.Cu exists:
```bash
grep -c "net_name.*+1V2" "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb"
```
Expected: At least 1 match (the zone definition).

---

## Task 2: Route Filter Nets (AVDD33_FILT, BIASDA_FILT, PLLFILT)

**Why:** These are analog filter caps that connect BGA pads to nearby passives. They failed the BGA fanout because they're not escape routes — they're short local connections. Route them as single-ended nets with the A* router.

**Physical layout:**
- BIASDA_FILT: U5 pad A4 (113.8, 62.3) → C30 (119.2, 63.2) = ~5.7mm
- AVDD33_FILT: U5 pad B1 (112.3, 62.8) → ferrite bead (110.5, 68.2) = ~5.8mm, then ferrite → C3 (131.9, 93.6) = ~32mm
- PLLFILT: On USB Hub circuit (not U5) — C32 (169.5, 93.4) to U6 area

**Files:**
- Input: `hardware/kvm-carrier-phase1.kicad_pcb`
- Output: `hardware/kvm-carrier-phase1.kicad_pcb` (overwrite — same file)

- [ ] **Step 1: Route filter nets with A* router**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python route.py \
  "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb" \
  --overwrite \
  --nets AVDD33_FILT BIASDA_FILT PLLFILT \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --grid-step 0.05 --max-iterations 500000 --max-ripup 3 --via-cost 20 \
  --auto --verbose
```

Expected: 3/3 nets routed. These are simple point-to-point connections that should succeed easily — the A* router failed on them before only because they were filtered into the BGA fanout category.

- [ ] **Step 2: If any filter net fails, check verbose output**

If a net fails, the verbose output will show which pads couldn't connect and where obstacles blocked the path. Likely fix: the BGA fanout traces are blocking the path. Try with `--max-ripup 5` to let the router temporarily remove blocking fanout traces and re-route them.

```bash
# Fallback with higher ripup
uv run --with numpy --with scipy --with shapely python route.py \
  "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb" \
  --overwrite \
  --nets AVDD33_FILT BIASDA_FILT PLLFILT \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --grid-step 0.05 --max-iterations 500000 --max-ripup 5 --via-cost 20 \
  --auto --verbose
```

---

## Task 3: Re-run BGA Fanout for 4 Signal Nets (Vertical Escape)

**Why:** HDMICP, HDMID0N, HDMID1P, CSI_CKP failed to escape the 0.5mm-pitch BGA array with horizontal escape. Vertical escape may find channels that horizontal couldn't.

**Files:**
- Input: `hardware/kvm-carrier-phase1.kicad_pcb`
- Output: `hardware/kvm-carrier-phase2.kicad_pcb`

- [ ] **Step 1: Copy phase1 to phase2 as starting point**

```bash
cp "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb" "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb"
```

- [ ] **Step 2: Run BGA fanout with vertical escape on the 4 failing nets**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python bga_fanout.py \
  "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb" \
  --output "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb" \
  --component U5 \
  --nets HDMICP HDMID0N HDMID1P CSI_CKP \
  --primary-escape vertical \
  --rebalance-escape \
  --check-for-previous \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2
```

Expected: 4/4 nets escape. `--check-for-previous` skips already-fanned pads so it won't conflict with the 42 pads that already escaped. `--rebalance-escape` redistributes direction assignments after initial pass.

- [ ] **Step 3: Check output for success/failure count**

The tool prints a summary like `42/50 pads escaped`. With `--check-for-previous`, it should report `4/4 pads escaped` for the targeted nets.

If any fail, note which ones and proceed to Step 4.

- [ ] **Step 4: Fallback — reduced track width for remaining failures**

If any of the 4 nets still fail with vertical escape:

```bash
uv run --with numpy --with scipy --with shapely python bga_fanout.py \
  "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb" \
  --output "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb" \
  --component U5 \
  --nets <FAILING_NET_NAMES> \
  --primary-escape vertical \
  --rebalance-escape \
  --check-for-previous \
  --layers F.Cu B.Cu \
  --track-width 0.15 --clearance 0.10 --via-size 0.45 --via-drill 0.2
```

The reduced 0.15mm track + 0.10mm clearance = 0.25mm per channel (vs 0.35mm at standard width), giving 0.25mm extra margin in the 0.5mm pitch grid.

---

## Task 4: Route CSI Differential Pairs (3 pairs, 6 nets)

**Why:** CSI_CKP/CKN, CSI_D0P/D0N, CSI_D1P/D1N connect U5 to J10 (CSI FPC, ~72mm run). These are 100-ohm differential pairs requiring length matching within 0.5mm per pair.

**Note:** Some halves of these pairs may already be routed by the A* pass. `route_diff.py` with rip-up will handle this — it rips up single-ended routes and re-routes as proper diff pairs.

**Files:**
- Input: `hardware/kvm-carrier-phase2.kicad_pcb`
- Output: `hardware/kvm-carrier-phase3.kicad_pcb`

- [ ] **Step 1: Copy phase2 to phase3**

```bash
cp "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb" "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb"
```

- [ ] **Step 2: Route CSI clock pair first (most timing-critical)**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb" \
  --overwrite \
  --nets "CSI_CK*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 5 \
  --max-iterations 500000 \
  --length-match-tolerance 0.5 \
  --diff-pair-intra-match \
  --via-cost 20 \
  --verbose
```

Expected: CSI_CKP and CSI_CKN routed as a matched pair from U5 BGA escape vias southward to J10. Length mismatch within 0.5mm.

- [ ] **Step 3: Route CSI data lane 0**

```bash
uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb" \
  --overwrite \
  --nets "CSI_D0*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 5 \
  --max-iterations 500000 \
  --length-match-tolerance 0.5 \
  --diff-pair-intra-match \
  --via-cost 20 \
  --verbose
```

- [ ] **Step 4: Route CSI data lane 1**

```bash
uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb" \
  --overwrite \
  --nets "CSI_D1*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 5 \
  --max-iterations 500000 \
  --length-match-tolerance 0.5 \
  --diff-pair-intra-match \
  --via-cost 20 \
  --verbose
```

- [ ] **Step 5: Verify CSI pair length matching**

Check the verbose output from each run. `route_diff.py` prints length matching results per pair. Verify:
- Each pair P/N mismatch < 0.5mm
- All 6 nets connected (no unrouted segments)

If a pair fails to route, the verbose output will indicate the obstruction. Likely fix: increase `--max-ripup` to 7 or add `--can-swap-to-top-layer` to allow the router more flexibility.

---

## Task 5: Route Ethernet Differential Pairs (2 pairs, 4 nets)

**Why:** ETH_TXP/TXN, ETH_RXP/RXN connect U5 to J9 (RJ45, ~70mm run). These are 100-ohm differential pairs with 1.0mm length matching tolerance (Ethernet is more forgiving than CSI).

**Files:**
- Input: `hardware/kvm-carrier-phase3.kicad_pcb`
- Output: `hardware/kvm-carrier-phase4.kicad_pcb`

- [ ] **Step 1: Copy phase3 to phase4**

```bash
cp "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb" "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb"
```

- [ ] **Step 2: Route Ethernet TX pair**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb" \
  --overwrite \
  --nets "ETH_TX*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 5 \
  --max-iterations 500000 \
  --length-match-tolerance 1.0 \
  --diff-pair-intra-match \
  --via-cost 20 \
  --verbose
```

Expected: TX pair routed from U5 area eastward to J9 at (184.4, 58.0). The router will find a corridor through or around the module headers (J1/J2).

- [ ] **Step 3: Route Ethernet RX pair**

```bash
uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb" \
  --overwrite \
  --nets "ETH_RX*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 5 \
  --max-iterations 500000 \
  --length-match-tolerance 1.0 \
  --diff-pair-intra-match \
  --via-cost 20 \
  --verbose
```

- [ ] **Step 4: If Ethernet routing fails — increase ripup and try layer swap**

The most likely failure mode is congestion in the J1/J2 module header corridor. If either pair fails:

```bash
uv run --with numpy --with scipy --with shapely python route_diff.py \
  "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb" \
  --overwrite \
  --nets "ETH_TX*" "ETH_RX*" \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --diff-pair-gap 0.15 \
  --grid-step 0.05 \
  --max-ripup 7 \
  --max-iterations 1000000 \
  --length-match-tolerance 1.0 \
  --diff-pair-intra-match \
  --mps-layer-swap \
  --can-swap-to-top-layer \
  --via-cost 10 \
  --verbose
```

Key changes: `--max-ripup 7` (more aggressive rip-up), `--mps-layer-swap` (enable layer swapping in MPS ordering), `--can-swap-to-top-layer` (allow F.Cu usage at stubs), `--via-cost 10` (cheaper vias = more willing to switch layers), `--max-iterations 1000000` (more search budget).

- [ ] **Step 5: Verify Ethernet pair length matching**

Check verbose output. Verify:
- Each pair P/N mismatch < 1.0mm
- All 4 nets connected

---

## Task 6: Route HDMI Control Signals (DDC_SDA, DDC_SCL, HPD)

**Why:** Low-speed I2C (100kHz) and DC hot-plug-detect from J6 to U5 (~12mm). Routed last because diff pair routes in tasks 4-5 reshape the congestion map.

**Files:**
- Input: `hardware/kvm-carrier-phase4.kicad_pcb`
- Output: `hardware/kvm-carrier-routed.kicad_pcb`

- [ ] **Step 1: Route with A* on F.Cu/B.Cu**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/.tools/KiCadRoutingTools

uv run --with numpy --with scipy --with shapely python route.py \
  "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb" \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --nets DDC_SDA DDC_SCL HPD \
  --layers F.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --grid-step 0.05 --max-iterations 500000 --max-ripup 3 --via-cost 20 \
  --auto --verbose
```

Expected: 3/3 nets routed. These are short (~12mm), simple single-ended signals. With the diff pairs now routed, the congestion between J6 and U5 should have clear channels.

- [ ] **Step 2: Fallback — route on inner layer with vias**

If any of the 3 nets fail on F.Cu/B.Cu, route them through In1.Cu (GND plane). DDC is 100kHz I2C and HPD is DC — cutting through the GND pour for 3 vias is negligible.

```bash
uv run --with numpy --with scipy --with shapely python route.py \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --overwrite \
  --nets <FAILING_NET_NAMES> \
  --layers F.Cu In1.Cu B.Cu \
  --track-width 0.2 --clearance 0.15 --via-size 0.45 --via-drill 0.2 \
  --grid-step 0.05 --max-iterations 500000 --max-ripup 3 --via-cost 20 \
  --layer-costs 1.0 2.0 1.0 \
  --auto --verbose
```

`--layer-costs 1.0 2.0 1.0` penalizes In1.Cu routing (cost 2x) so the router prefers F.Cu/B.Cu but will use the inner layer when needed.

---

## Task 7: Validate — DRC, Length Matching, Render

**Files:**
- Input: `hardware/kvm-carrier-routed.kicad_pcb`

- [ ] **Step 1: Run DRC**

```bash
kicad-cli pcb drc \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --format json \
  --exit-code-violations \
  --refill-zones
```

Expected: Exit code 0 (no violations). If violations found, the JSON output will list each one with location, type, and severity.

**Common violations to check:**
- Unconnected items (should be 0 — the whole point of this plan)
- Clearance violations (common near BGA and diff pairs — may need tweaking)
- Track width violations (should be clean if we used 0.2mm everywhere)

- [ ] **Step 2: Check for unconnected nets specifically**

```bash
kicad-cli pcb drc \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --format json --refill-zones 2>&1 | python3 -c "
import json, sys
data = json.load(sys.stdin)
unconnected = [v for v in data.get('violations', []) if 'unconnected' in v.get('type', '').lower()]
print(f'Unconnected items: {len(unconnected)}')
for u in unconnected:
    print(f'  {u}')
"
```

Expected: `Unconnected items: 0`

- [ ] **Step 3: Render board for visual inspection**

```bash
kicad-cli pcb render \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --output "$ROOT/hardware/exports/kvm-carrier-routed-front.png" \
  --side front --width 2000

kicad-cli pcb render \
  "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --output "$ROOT/hardware/exports/kvm-carrier-routed-back.png" \
  --side back --width 2000
```

Show renders to user for visual review.

- [ ] **Step 4: Clean up intermediate files**

Once DRC passes and renders look good:

```bash
rm -f "$ROOT/hardware/kvm-carrier-phase1.kicad_pcb"
rm -f "$ROOT/hardware/kvm-carrier-phase2.kicad_pcb"
rm -f "$ROOT/hardware/kvm-carrier-phase3.kicad_pcb"
rm -f "$ROOT/hardware/kvm-carrier-phase4.kicad_pcb"
```

- [ ] **Step 5: Commit the final routed board**

```bash
cd "$ROOT"
git add hardware/kvm-carrier-routed.kicad_pcb
git commit -m "feat(routing): 100% route completion — 17 remaining nets routed

- +1V2: copper zone on In1.Cu via route_planes.py
- Filter nets (AVDD33_FILT, BIASDA_FILT, PLLFILT): A* single-ended
- BGA escape (HDMICP, HDMID0N, HDMID1P, CSI_CKP): vertical fanout
- CSI diff pairs (CK, D0, D1): route_diff.py, 0.5mm length match
- Ethernet diff pairs (TX, RX): route_diff.py, 1.0mm length match
- HDMI control (DDC_SDA, DDC_SCL, HPD): A* single-ended

DRC: 0 violations, 0 unconnected nets"
```

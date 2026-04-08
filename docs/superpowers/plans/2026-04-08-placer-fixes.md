# Placer SOTA Fixes Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fix 9 placement issues to produce consistent, routable placements — currently 0 shorts on good placement but 42 failed nets on bad placement.

**Architecture:** Three P0 fixes (density feedback, warm-start, module pairing) address root cause of inconsistency. Six P1 fixes address specific failure modes. All changes in Python placer code.

**Tech Stack:** Python, PyTorch, TOML constraints

---

### Task 1: Density Weight Feedback Loop

**Files:**
- Modify: `scripts/kicad/placer/fast_placer.py:43,150-154,182-184`

The density weight `w_dn` is fixed at 2.0. ePlace/DREAMPlace dynamically adjust this per-iteration. Without feedback, the wirelength-density balance depends on initial conditions — the root cause of inconsistent results.

- [ ] **Step 1: Add density weight update after each iteration**

In `fast_placer.py`, replace the fixed `w_dn` usage with a feedback loop. After computing overflow each iteration, adjust `w_dn`:

```python
# At line 150, before the loop, add:
w_dn_current = w_dn  # initial value (2.0)
target_overflow = target_density  # use same target

# Inside the loop, after density_bell_grad returns overflow (line 165-167):
# Add after line 167:
            # ePlace density weight feedback: increase w_dn when overflow
            # is above target, decrease when below. This self-balances
            # the wirelength-density tradeoff regardless of initial conditions.
            if overflow > target_overflow:
                w_dn_current *= 1.0 + 0.01 * (overflow - target_overflow)
            else:
                w_dn_current *= 0.995
            w_dn_current = max(0.1, min(w_dn_current, 50.0))  # clamp

# At line 182, change w_dn to w_dn_current:
            grad = (grad_wl
                    + w_dn_current * (wl_norm / dn_norm) * grad_dn
                    + w_nr * (wl_norm / nr_norm) * grad_nr)
```

- [ ] **Step 2: Run pipeline and verify**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "DRC:|ovfl|w_dn"
```

Expected: overflow should decrease over iterations as w_dn adapts.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/fast_placer.py
git commit -m "feat: ePlace-style density weight feedback loop in placer"
```

---

### Task 2: Warm-Start Across Rounds

**Files:**
- Modify: `scripts/kicad/fast_loop.py:771`
- Modify: `scripts/kicad/place_from_designgraph.py:98,121-169`

The placer restarts from a uniform grid every round, discarding previous placement. DREAMPlace warm-starts from previous positions.

- [ ] **Step 1: Pass previous placement to place()**

In `place_from_designgraph.py`, add `prev_positions` parameter:

```python
# Change function signature (line 98):
def place(pi: PlacerInput, cfg: BoardConfig, device: str = "auto",
          net_weights: dict[str, float] | None = None,
          exclusion_zones_mm: list[tuple[float, float, float, float]] | None = None,
          prev_positions: dict[str, tuple[float, float]] | None = None,
) -> dict[str, tuple[float, float]]:
```

After the edge/fixed `initial_positions` block (after line 168), add:

```python
    # Warm-start from previous round's positions (if available).
    # Edge/fixed positions already set above take priority.
    if prev_positions:
        for ref, (px, py) in prev_positions.items():
            idx = None
            for i, cr in enumerate(pi.comp_refs):
                if cr == ref:
                    idx = i
                    break
            if idx is not None and idx not in initial_positions:
                initial_positions[idx] = (px, py)
        print(f"  Warm-start: {len(prev_positions)} positions from previous round")
```

- [ ] **Step 2: Pass prev_placed from fast_loop.py**

In `fast_loop.py` line 771, change:

```python
        placed = place(pi, cfg, net_weights=net_weights, exclusion_zones_mm=cart_excl,
                       prev_positions={r: (x, y) for r, (x, y, _) in prev_placed.items()} if prev_placed else None)
```

- [ ] **Step 3: Run pipeline 3 rounds and verify convergence**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 3 2>&1 | grep -E "DRC:|Warm"
```

Expected: Round 1+ should show "Warm-start: N positions" and produce fewer violations than round 0.

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/fast_loop.py scripts/kicad/place_from_designgraph.py
git commit -m "feat: warm-start placer from previous round's positions"
```

---

### Task 3: Module Pairing in Objective

**Files:**
- Modify: `scripts/kicad/placer/fast_placer.py:26-50,169-184`
- Modify: `scripts/kicad/place_from_designgraph.py:98,172-190`

Module headers (J1+J3, J2+J4) are paired post-legalization, destroying the analytical optimization. Instead, treat each pair as a rigid body in the placer — one position variable per pair.

- [ ] **Step 1: Add module_pairs parameter to place_fast()**

In `fast_placer.py`, add parameter:

```python
def place_fast(
    ...
    module_pairs: list[tuple[int, int, float]] | None = None,  # (idx_a, idx_b, spacing_mm)
) -> Tensor:
```

After the near-constraint tensor setup (line 116), add:

```python
    # Module pair penalty: force paired headers to same Y, fixed X spacing.
    # This replaces the post-legalization re-pairing step.
    pair_penalty_weight = 10.0  # strong — these must stay aligned
```

In the gradient computation (after line 170), add a pairing gradient:

```python
            # 4. Module pair gradient (keep pairs aligned)
            grad_pair = torch.zeros_like(pos)
            if module_pairs:
                for (ia, ib, sp_mm) in module_pairs:
                    sp = sp_mm * MM_TO_UM
                    # Y must match
                    dy = y[ia, 1] - y[ib, 1]
                    grad_pair[ia, 1] += dy * pair_penalty_weight
                    grad_pair[ib, 1] -= dy * pair_penalty_weight
                    # X must be exactly `spacing` apart
                    dx = y[ib, 0] - y[ia, 0] - sp
                    grad_pair[ia, 0] -= dx * pair_penalty_weight
                    grad_pair[ib, 0] += dx * pair_penalty_weight
```

Add to the total gradient (line 182):

```python
            pair_norm = grad_pair.norm().clamp(min=1e-6)
            grad = (grad_wl
                    + w_dn_current * (wl_norm / dn_norm) * grad_dn
                    + w_nr * (wl_norm / nr_norm) * grad_nr
                    + pair_penalty_weight * (wl_norm / pair_norm) * grad_pair)
```

- [ ] **Step 2: Pass module pairs from place_from_designgraph.py**

In `place_from_designgraph.py`, extract module pairs from constraints and pass to `place_fast()`:

```python
    # Extract module pairs for the placer objective.
    module_pairs = []
    for mc in pi.module_constraints:
        headers = mc.get("headers", [])
        spacing = mc.get("spacing", 25.0)
        refs_in_placer = [(h, pi.comp_refs.index(h)) for h in headers if h in pi.comp_refs]
        if len(refs_in_placer) >= 2:
            idx_a = refs_in_placer[0][1]
            idx_b = refs_in_placer[1][1]
            module_pairs.append((idx_a, idx_b, spacing))

    positions_mm = place_fast(
        ...
        module_pairs=module_pairs if module_pairs else None,
    )
```

- [ ] **Step 3: Run pipeline and verify headers are aligned**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "DRC:|module|pair"
```

Check render: headers should be at same Y position.

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/placer/fast_placer.py scripts/kicad/place_from_designgraph.py
git commit -m "feat: module header pairing in analytical placement objective"
```

---

### Task 4: RUDY Target Reset

**Files:**
- Modify: `scripts/kicad/placer/fast_grad.py:138-229`

The RUDY modulation monotonically reduces density targets. Fix: apply modulation relative to original target, not current.

- [ ] **Step 1: This is not currently active in fast_grad.py**

The `density_bell_grad` function in `fast_grad.py` does NOT have RUDY modulation — it uses a fixed `target_density` parameter. The RUDY issue was in the `analytical.py` DensityFieldPenalty class which is not used by `fast_placer.py`.

Since we use `fast_placer.py` (not `analytical.py`), this issue is NOT APPLICABLE. Skip.

- [ ] **Step 2: Commit skip note**

No code change needed.

---

### Task 5: Component-Size-Aware Density in fast_grad.py

**Files:**
- Modify: `scripts/kicad/placer/fast_grad.py:162-164`

The tent function uses fixed `spread = bin_size_um` for all components, ignoring component sizes. A 0402 cap and a 20mm BGA contribute equally.

- [ ] **Step 1: Use per-component spread**

In `fast_grad.py` line 162-164, replace:

```python
    # Spread radius: each component affects bins within this distance
    # Use bin_size as the spread radius (not component size) for uniform density
    spread = bin_size_um  # fixed spread for all components
```

with:

```python
    # Spread radius: per-component, based on actual dimensions.
    # Each component affects bins proportional to its physical size.
    spread_x = torch.maximum(comp_widths, torch.tensor(bin_size_um, device=device))  # (N,)
    spread_y = torch.maximum(comp_heights, torch.tensor(bin_size_um, device=device))
```

Then update the tent function at lines 172-175 to use per-component spreads:

```python
    dx = (cx.unsqueeze(1) - bin_x.unsqueeze(0))  # (N, Mx)
    tent_x = torch.clamp(1.0 - dx.abs() / spread_x.unsqueeze(1), min=0.0)  # (N, Mx)

    dy = (cy.unsqueeze(1) - bin_y.unsqueeze(0))  # (N, My)
    tent_y = torch.clamp(1.0 - dy.abs() / spread_y.unsqueeze(1), min=0.0)  # (N, My)
```

- [ ] **Step 2: Run pipeline and verify density field**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "DRC:|ovfl"
```

Expected: overflow should decrease more smoothly as large components correctly influence density.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/fast_grad.py
git commit -m "feat: per-component density spread based on actual dimensions"
```

---

### Task 6: Edge Connector Spacing

**Files:**
- Modify: `scripts/kicad/place_from_designgraph.py:125-165`

Edge connectors are all placed at `board_width/2` horizontally then never spread.

- [ ] **Step 1: Space connectors evenly along their edge**

In `place_from_designgraph.py`, after collecting all edge connectors per edge, compute non-overlapping X positions. Replace the current per-edge loop (lines 125-165) with:

After all edge connectors are collected, for each edge, sort by priority/size and space them evenly:

```python
    # For top/bottom edges: distribute connectors evenly along the edge
    for edge_name in ["top", "bottom"]:
        edge_comps = [(idx, pi.comp_widths[idx]) for idx in edge_indices.get(edge_name, [])]
        if not edge_comps:
            continue
        total_width = sum(w for _, w in edge_comps)
        available = bw - 2 * cfg.edge_margin
        if total_width > available:
            gap = 0
        else:
            gap = (available - total_width) / max(len(edge_comps), 1)
        x_cursor = cfg.edge_margin
        for idx, w in edge_comps:
            y = h / 2 + cfg.edge_margin if edge_name == "top" else bh - h / 2 - cfg.edge_margin
            initial_positions[idx] = (x_cursor + w / 2, y)
            x_cursor += w + gap
```

This replaces the current approach that centers each connector at `bw/2`.

- [ ] **Step 2: Run pipeline and verify connector spacing in render**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep "Fixed positions"
```

Check render: top-edge connectors should be spaced along the edge, not stacked.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/place_from_designgraph.py
git commit -m "feat: distribute edge connectors evenly along board edges"
```

---

### Task 7: Connector Keepout Zones

**Files:**
- Modify: `scripts/kicad/fast_loop.py:748-769`

Connectors have physical bodies extending into the board but no keepout zones.

- [ ] **Step 1: Add connector body exclusion zones**

In `fast_loop.py`, after the BGA corridor exclusion block (line 769), add:

```python
        # Connector body exclusion zones: prevent other components from
        # being placed inside the physical body of edge connectors.
        conn_excl = []
        for i, ref in enumerate(pi.comp_refs):
            if ref.startswith("J") and ref in fixed_refs:
                w, h = pi.comp_widths[i], pi.comp_heights[i]
                if ref in positions:
                    cx, cy = positions[ref]
                elif ref in prev_placed:
                    cx, cy = prev_placed[ref][0], prev_placed[ref][1]
                else:
                    continue
                # Add exclusion zone for the connector body + 2mm margin
                margin = 2.0
                conn_excl.append((cx - w/2 - margin, cy - h/2 - margin, w + 2*margin, h + 2*margin))
        if conn_excl:
            log(f"  Connector keepouts: {len(conn_excl)} zones")
        cart_excl = cart_excl + conn_excl
```

- [ ] **Step 2: Run pipeline and verify**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep -E "Connector keepout|DRC:"
```

Expected: "Connector keepouts: N zones" in output.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/fast_loop.py
git commit -m "feat: connector body exclusion zones in placer"
```

---

### Task 8: Conservative Gamma Schedule

**Files:**
- Modify: `scripts/kicad/placer/fast_placer.py:153-154`

Gamma doubles every `gamma_step` iterations — too aggressive. DREAMPlace uses 1.1-1.5x increases conditioned on overflow improvement.

- [ ] **Step 1: Condition gamma increase on overflow decrease**

In `fast_placer.py`, replace lines 153-154:

```python
            if it > 0 and it % gamma_step == 0:
                gamma *= 2.0
```

with:

```python
            if it > 0 and it % gamma_step == 0:
                if overflow < prev_overflow * 0.95:  # only increase if 5% improvement
                    gamma *= 1.5  # conservative (was 2.0)
                prev_overflow = overflow
```

Add `prev_overflow = 1.0` before the loop (after line 148):

```python
    prev_overflow = 1.0
```

- [ ] **Step 2: Run pipeline and verify**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep "γ"
```

Expected: gamma increases more slowly and only when overflow is decreasing.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/fast_placer.py
git commit -m "feat: conservative gamma schedule conditioned on overflow improvement"
```

---

### Task 9: Deterministic Seeding

**Files:**
- Modify: `scripts/kicad/placer/fast_placer.py:55-58`

No random seed is set, causing non-reproducible results.

- [ ] **Step 1: Add seed parameter and set it**

In `fast_placer.py`, add parameter to `place_fast()`:

```python
def place_fast(
    ...
    seed: int = 42,
) -> Tensor:
```

At the top of the function (after the device selection, line 57):

```python
    torch.manual_seed(seed)
    if dev.type == "cuda":
        torch.cuda.manual_seed(seed)
```

- [ ] **Step 2: Verify determinism**

Run twice and compare:

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep "DRC:" > /tmp/run1.txt
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | grep "DRC:" > /tmp/run2.txt
diff /tmp/run1.txt /tmp/run2.txt
```

Expected: identical DRC results (or very close — some GPU nondeterminism may remain).

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/fast_placer.py
git commit -m "feat: deterministic seeding for reproducible placement"
```

---

## Self-Review

1. **Spec coverage:** All 9 issues covered. Task 4 (RUDY reset) identified as not applicable since we use `fast_placer.py` not `analytical.py`.
2. **Placeholder scan:** All steps have exact code, file paths, and commands.
3. **Type consistency:** `w_dn_current` (Task 1) used consistently. `module_pairs` parameter type matches across files. `prev_positions` dict type consistent.

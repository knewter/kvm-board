# Cypress-Style Placer Improvements Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Port fixed macro halos and net crossing penalty from Cypress into our analytical placer to reduce unconnected items from 37 to under 25.

**Architecture:** Two additions to `analytical.py`: (1) inflate BGA/QFN component sizes in the density term at init time, (2) add a differentiable net crossing loss term in the optimization loop. RUDY congestion modulation and escape corridor exclusions are removed (replaced by these two features).

**Tech Stack:** Python 3.12, PyTorch (CPU), existing analytical placer infrastructure.

---

### Task 1: Add Config Fields

**Files:**
- Modify: `scripts/kicad/board_config.py:66-79`

- [ ] **Step 1: Add macro halo and net crossing config fields**

In `scripts/kicad/board_config.py`, add these fields after the existing `analytical_bga_weight` line (currently line 74):

```python
    analytical_macro_halo_mm: float = 2.0    # mm added to each side of BGA/QFN in density term
    analytical_net_crossing_weight: float = 1.0
    analytical_net_crossing_overflow_threshold: float = 0.25
```

Also remove `analytical_rudy_interval` (line 71) since RUDY is being removed.

- [ ] **Step 2: Commit**

```bash
git add scripts/kicad/board_config.py
git commit -m "config: add macro halo and net crossing weight fields, remove rudy interval"
```

---

### Task 2: Implement Fixed Macro Halos

**Files:**
- Modify: `scripts/kicad/placer/analytical.py:145-202`

- [ ] **Step 1: Add macro halo inflation in __init__**

In `scripts/kicad/placer/analytical.py`, replace the component geometry block (lines 145-151) with:

```python
        # Component geometry in microns — with macro halos for BGA/QFN.
        # Halos inflate the density term's view of BGA/QFN components,
        # pushing neighbors away to create routing channels.
        # Cypress/AutoDMP approach: fixed inflation at init, not gradual.
        halo_um = getattr(self, '_macro_halo_mm', 0.0) * MM_TO_UM
        widths_um = [w * MM_TO_UM for w in comp_widths_mm]
        heights_um = [h * MM_TO_UM for h in comp_heights_mm]
        if halo_um > 0 and bga_indices:
            for idx in bga_indices:
                widths_um[idx] += 2 * halo_um
                heights_um[idx] += 2 * halo_um
            print(f"  Macro halos: {len(bga_indices)} BGA/QFN inflated by {halo_um / MM_TO_UM:.1f}mm/side")

        self._comp_widths_um = torch.tensor(widths_um, dtype=torch.float32, device=self.device)
        self._comp_heights_um = torch.tensor(heights_um, dtype=torch.float32, device=self.device)
```

- [ ] **Step 2: Pass halo config from layout_board.py**

In `scripts/kicad/layout_board.py`, where the `AnalyticalPlacer` is constructed (the block starting with `placer = AnalyticalPlacer(`), add this line right after the constructor call (after the existing `placer._lr_scale = ...` line):

```python
    placer._macro_halo_mm = cfg.analytical_macro_halo_mm
```

Note: `_macro_halo_mm` must be set BEFORE `__init__` runs. Since it's read in `__init__`, we need to pass it as a constructor argument instead. Add `macro_halo_mm: float = 0.0` to the `__init__` signature (after `routing_feedback`), and change the reference from `getattr(self, '_macro_halo_mm', 0.0)` to just `macro_halo_mm`. Then pass it in the constructor:

```python
    placer = AnalyticalPlacer(
        ...existing args...,
        macro_halo_mm=cfg.analytical_macro_halo_mm,
    )
```

- [ ] **Step 3: Remove escape corridor soft exclusions**

In `analytical.py`, remove lines 253-262 (the escape corridor block):

```python
        # Escape corridor soft exclusions (BGA fanout paths)
        if escape_corridors:
            ...
```

The macro halos replace this functionality more directly.

- [ ] **Step 4: Run pipeline to verify halos don't break legalization**

```bash
mise run kicad:gen && mise run kicad:layout && mise run kicad:route:auto 2>&1 | grep -E "Shorts:|Unconnected:|overlap|Legalization|Macro halos"
```

Expected: "Macro halos: 3 BGA/QFN inflated by 2.0mm/side", zero overlaps at legalization, 0 shorts. If legalization fails, reduce `analytical_macro_halo_mm` to 1.0 in `board_config.py` and rerun.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/analytical.py scripts/kicad/layout_board.py
git commit -m "feat: fixed macro halos for BGA/QFN (Cypress-style)"
```

---

### Task 3: Implement Net Crossing Penalty

**Files:**
- Create: `scripts/kicad/placer/net_crossing.py`

- [ ] **Step 1: Create the NetCrossing module**

Create `scripts/kicad/placer/net_crossing.py`:

```python
"""Net crossing penalty for PCB placement.

Ported from Cypress (ISPD 2025, NVIDIA): computes a differentiable
penalty for nets whose source-sink segments cross. Uses a bell function
to smooth the crossing indicator so gradients flow cleanly.

Reference: dreamplace/ops/net_crossing/src/net_crossing.cpp
"""

import torch
from torch import nn, Tensor


def _bell(x: Tensor, lam: float = 2.0, mu: float = 2.0, sigma: float = 1.0) -> Tensor:
    """Smooth bell function: 1.0 at center, 0.0 outside [-0.5, 0.5].

    bell(x) = 1 - λx²           if |x| ≤ 0.5
            = μ(σ - |x|)²       if 0.5 < |x| ≤ 1
            = 0                  otherwise
    """
    abs_x = x.abs()
    result = torch.zeros_like(x)
    inner = abs_x <= 0.5
    outer = (abs_x > 0.5) & (abs_x <= 1.0)
    result[inner] = 1.0 - lam * x[inner] ** 2
    result[outer] = mu * (sigma - abs_x[outer]) ** 2
    return result


class NetCrossing(nn.Module):
    """Differentiable net crossing penalty.

    Decomposes nets into source-sink pin pairs, computes smooth crossing
    indicators for all segment pairs from different nets, returns total
    crossing loss.

    Parameters
    ----------
    pin_comp_idx : Tensor (num_nets, max_pins) int64
        Component index for each pin.
    pin_offset_x, pin_offset_y : Tensor (num_nets, max_pins) float32
        Pin offsets from component center, in microns.
    net_mask : Tensor (num_nets, max_pins) bool
        Which entries are valid pins.
    """

    def __init__(self, pin_comp_idx: Tensor, pin_offset_x: Tensor,
                 pin_offset_y: Tensor, net_mask: Tensor):
        super().__init__()
        self.register_buffer("pin_comp_idx", pin_comp_idx)
        self.register_buffer("pin_offset_x", pin_offset_x)
        self.register_buffer("pin_offset_y", pin_offset_y)
        self.register_buffer("net_mask", net_mask)

        # Pre-compute source-sink segment pairs across all nets.
        # Each net's source is pin 0, sinks are pins 1..N.
        # We store (net_idx, src_pin_col, sink_pin_col) for each segment.
        segments = []  # (net_idx, src_col, sink_col)
        num_nets = net_mask.shape[0]
        for i in range(num_nets):
            valid_cols = net_mask[i].nonzero(as_tuple=True)[0]
            if len(valid_cols) < 2:
                continue
            src_col = valid_cols[0].item()
            for sink_col in valid_cols[1:]:
                segments.append((i, src_col, sink_col.item()))

        self._num_segments = len(segments)
        if segments:
            seg_t = torch.tensor(segments, dtype=torch.int64)
            self.register_buffer("_seg_net", seg_t[:, 0])
            self.register_buffer("_seg_src_col", seg_t[:, 1])
            self.register_buffer("_seg_sink_col", seg_t[:, 2])
        else:
            self.register_buffer("_seg_net", torch.zeros(0, dtype=torch.int64))
            self.register_buffer("_seg_src_col", torch.zeros(0, dtype=torch.int64))
            self.register_buffer("_seg_sink_col", torch.zeros(0, dtype=torch.int64))

        print(f"  Net crossings: {self._num_segments} source-sink segments from {num_nets} nets")

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total crossing loss.

        Parameters
        ----------
        positions : Tensor (num_comps, 2) float32
            Current component positions in microns.

        Returns
        -------
        Tensor scalar — total crossing penalty (differentiable).
        """
        if self._num_segments < 2:
            return torch.tensor(0.0, device=positions.device, requires_grad=True)

        # Compute pin positions for each segment endpoint
        # src_x[i] = positions[comp_idx[net, src_col], 0] + offset_x[net, src_col]
        seg_net = self._seg_net
        seg_src = self._seg_src_col
        seg_sink = self._seg_sink_col

        src_comp = self.pin_comp_idx[seg_net, seg_src]   # (S,)
        sink_comp = self.pin_comp_idx[seg_net, seg_sink]  # (S,)

        x1 = positions[src_comp, 0] + self.pin_offset_x[seg_net, seg_src]
        y1 = positions[src_comp, 1] + self.pin_offset_y[seg_net, seg_src]
        x2 = positions[sink_comp, 0] + self.pin_offset_x[seg_net, seg_sink]
        y2 = positions[sink_comp, 1] + self.pin_offset_y[seg_net, seg_sink]

        # Vectorized pairwise crossing computation.
        # For S segments, compute S*(S-1)/2 pairs.
        # Use broadcasting: expand to (S, S) then mask upper triangle.
        S = self._num_segments

        # Segment i: (x1[i],y1[i]) -> (x2[i],y2[i])
        # Segment j: (x1[j],y1[j]) -> (x2[j],y2[j])
        # Parametric intersection: t,u from line-line formula
        # t = ((x1i-x1j)*(y1j-y2j) - (y1i-y1j)*(x1j-x2j)) /
        #     ((x1i-x2i)*(y1j-y2j) - (y1i-y2i)*(x1j-x2j))

        dx_i = x2 - x1  # (S,)
        dy_i = y2 - y1
        dx_j = x2.unsqueeze(0) - x1.unsqueeze(0)  # will broadcast

        # For efficiency on 300 segments, use a loop over chunks
        # rather than a full S×S matrix (which would be 90K entries — fine for CPU)
        total = torch.tensor(0.0, device=positions.device)

        for i in range(S):
            # Skip same-net pairs
            mask = seg_net[i + 1:] != seg_net[i]
            if not mask.any():
                continue
            j_idx = torch.arange(i + 1, S, device=positions.device)[mask]

            denom = dx_i[i] * dy_i[j_idx] - dy_i[i] * dx_i[j_idx]
            # Avoid division by zero (parallel segments)
            safe_denom = denom.clamp(min=1e-12)

            dx_ij = x1[i] - x1[j_idx]
            dy_ij = y1[i] - y1[j_idx]

            t = (dx_ij * dy_i[j_idx] - dy_ij * dx_i[j_idx]) / safe_denom
            u = -(dx_i[i] * dy_ij - dy_i[i] * dx_ij) / safe_denom

            crossing = _bell(t - 0.5) * _bell(u - 0.5)
            total = total + crossing.sum()

        return total
```

- [ ] **Step 2: Commit**

```bash
git add scripts/kicad/placer/net_crossing.py
git commit -m "feat: net crossing penalty module (Cypress port)"
```

---

### Task 4: Integrate Net Crossings into Optimization Loop

**Files:**
- Modify: `scripts/kicad/placer/analytical.py:243-304` (init) and `scripts/kicad/placer/analytical.py:421-460` (loop)

- [ ] **Step 1: Create NetCrossing term in __init__**

In `analytical.py`, after the near-constraint term (line 241), add:

```python
        # 5. Net crossing penalty (replaces RUDY congestion modulation)
        from placer.net_crossing import NetCrossing
        self._crossing_term = NetCrossing(
            pin_comp_idx=tensors["pin_comp_idx"],
            pin_offset_x=tensors["pin_offset_x"] * MM_TO_UM,
            pin_offset_y=tensors["pin_offset_y"] * MM_TO_UM,
            net_mask=tensors["net_mask"],
        ).to(self.device)
        self._w_xing_max = w_xing if w_xing is not None else 1.0
        self._xing_overflow_threshold = 0.25
```

Add `w_xing: float = 1.0` to the `__init__` signature. Pass it from `layout_board.py`:

```python
    placer = AnalyticalPlacer(
        ...existing args...,
        w_xing=cfg.analytical_net_crossing_weight,
    )
```

- [ ] **Step 2: Remove RUDY from __init__**

Delete the RUDY block (lines 243-251):

```python
        # 5. RUDY congestion estimator ...
        self._rudy = RUDYEstimator(...)
        if zone_pads:
            ...
```

Also delete the `self._net_tensors = tensors` line (299) — it was only used for RUDY bbox computation.

Remove the `RUDYEstimator` import at the top of the file.

- [ ] **Step 3: Replace RUDY update in optimization loop with net crossing**

Replace the RUDY block in the loop (lines 421-430):

```python
            # ---- RUDY congestion update (phase 2 only) ----
            if it % self.rudy_interval == 0:
                ...
```

With nothing — just delete it. The net crossing is computed as a loss term below, not as a density modulation.

Then in the gradient computation section (after line 444), add:

```python
            # ---- Net crossing penalty (activates after density settles) ----
            overflow = self._density_term._last_overflow
            if overflow < self._xing_overflow_threshold:
                xing_ramp = min(1.0, (self._xing_overflow_threshold - overflow) / 0.05)
                w_xing = self._w_xing_max * xing_ramp
                loss_xing = self._crossing_term(y)
                grad_xing = torch.autograd.grad(loss_xing, y)[0]
                grad_xing = torch.nan_to_num(grad_xing, nan=0.0)
            else:
                w_xing = 0.0
                loss_xing = torch.tensor(0.0, device=y.device)
                grad_xing = torch.zeros_like(grad_wl)
```

Update the total loss:

```python
            total_loss = loss_wl + w_dn * loss_dn + w_nr * loss_nr + w_xing * loss_xing
```

Update the gradient combination (replace existing `grad = (grad_wl + ...)` block):

```python
            xing_norm = grad_xing.norm().clamp(min=1e-6)

            grad = (grad_wl
                    + w_dn * (wl_norm / dn_norm) * grad_dn
                    + w_nr * (wl_norm / nr_norm) * grad_nr
                    + w_xing * (wl_norm / xing_norm) * grad_xing)
```

- [ ] **Step 4: Update diagnostics**

In the diagnostics dict (around line 551), add:

```python
                    "net_crossings": float(loss_xing.detach()) if w_xing > 0 else 0.0,
                    "w_xing": w_xing,
```

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/analytical.py
git commit -m "feat: integrate net crossing penalty, remove RUDY modulation"
```

---

### Task 5: Clean Up Dead Code

**Files:**
- Modify: `scripts/kicad/placer/analytical.py` (remove imports)
- Modify: `scripts/kicad/placer/congestion.py` (remove RUDYEstimator or mark dead)

- [ ] **Step 1: Remove RUDY imports and references**

In `analytical.py`, remove:
- The `from placer.congestion import RUDYEstimator` import
- The `self.rudy_interval = rudy_interval` assignment
- The `rudy_interval` parameter from `__init__` signature
- The `_compute_net_bboxes` method (search for `def _compute_net_bboxes`)

In `layout_board.py`, remove the `rudy_interval` arg if it's passed to the constructor (check — it may not be explicitly passed).

- [ ] **Step 2: Remove escape_corridors parameter**

In `analytical.py __init__`, remove the `escape_corridors` parameter and any references to it.

In `layout_board.py`, remove the `escape_corridors=escape_corridors` argument from the `AnalyticalPlacer()` constructor call, and the code that computes `escape_corridors` (search for `escape_corridors`).

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/analytical.py scripts/kicad/placer/congestion.py scripts/kicad/layout_board.py
git commit -m "cleanup: remove RUDY, escape corridors (replaced by net crossings + halos)"
```

---

### Task 6: Baseline Measurement and Validation

**Files:**
- None (testing only)

- [ ] **Step 1: Run pipeline 3 times, record results**

```bash
for i in 1 2 3; do
    echo "=== Run $i ==="
    mise run kicad:gen && mise run kicad:layout && mise run kicad:route:auto 2>&1 | grep -E "Shorts:|Unconnected:|Macro halos|Net crossings|overlap"
done
```

Record the 3 unconnected counts. Compute median. Target: median ≤ 25.

- [ ] **Step 2: Verify success criteria**

Check:
- 0 shorts in all 3 runs
- Legalization succeeds (zero overlaps) in all 3 runs
- "Macro halos: 3 BGA/QFN inflated" appears in output
- "Net crossings: N source-sink segments" appears in output
- Placement time < 60s (check diagnostics CSV timestamp range)

- [ ] **Step 3: If legalization fails, reduce halo**

If any run shows overlaps, edit `scripts/kicad/board_config.py` and reduce `analytical_macro_halo_mm` from 2.0 to 1.0. Rerun the 3-run test.

- [ ] **Step 4: Commit final tuning**

```bash
git add scripts/kicad/board_config.py
git commit -m "tune: macro halo size after validation runs"
```

---

### Task 7: Update Memory and Documentation

**Files:**
- Modify: `/home/jadams/.claude/projects/-mnt-MediaVolume-home-jadams-src-gitlab-daringbit-com-josh-kvm-board/memory/project_pcb_pipeline_status.md`

- [ ] **Step 1: Update memory with new results**

Update the project status memory with the new unconnected count and note which techniques were applied.

- [ ] **Step 2: Commit**

```bash
git add -A && git commit -m "docs: update status after Cypress-style placer improvements"
```

# Placement-Routing Co-Optimization Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Iterative placement-routing feedback loop that converges to <10 non-BGA shorts, 0 non-BGA unconnected, all signal nets connected.

**Architecture:** Six changes in dependency order — board widening, GPU acceleration, zone-aware RUDY, fanout-aware placement, routing feedback extraction, and an outer iteration loop (`iterate.py`) that ties them together. Each change is independently testable.

**Tech Stack:** Python 3.12+, PyTorch (CPU/CUDA), kipy IPC, KiCadRoutingTools (Rust A*), kicad-cli, mise

**Test runner:** `uv run tests/test_*.py` (tests use inline script metadata for deps)

**Working directories:**
- Placer code: `scripts/kicad/` (with `placer/` subpackage)
- Router code: `.tools/KiCadRoutingTools/`
- Board files: `hardware/`
- Tests: `scripts/kicad/tests/`

---

### Task 1: Board Widening (110 → 120mm)

**Files:**
- Modify: `scripts/kicad/board_config.py:40`
- Test: `scripts/kicad/tests/test_board_config.py`

- [ ] **Step 1: Update board width**

In `scripts/kicad/board_config.py`, change the `width` default:

```python
# Line 40: change 110.0 to 120.0
width:   float = 120.0   # mm
```

- [ ] **Step 2: Run existing board config tests**

```bash
cd scripts/kicad && uv run tests/test_board_config.py
```

Expected: All tests pass. If any test has a hardcoded 110mm assertion, update it to 120mm.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/board_config.py scripts/kicad/tests/test_board_config.py
git commit -m "feat(placer): widen board 110→120mm for routing corridor"
```

---

### Task 2: GPU Acceleration

**Files:**
- Modify: `scripts/kicad/placer/analytical.py`
- Test: `scripts/kicad/tests/test_analytical.py`

- [ ] **Step 1: Write test for device selection**

Add to `scripts/kicad/tests/test_analytical.py`:

```python
def test_device_selection_cpu():
    """AnalyticalPlacer defaults to CPU when no device specified."""
    import torch
    placer = make_small_placer(device=None)
    assert placer.device == torch.device('cpu')


def test_device_selection_explicit():
    """AnalyticalPlacer respects explicit device argument."""
    import torch
    placer = make_small_placer(device=torch.device('cpu'))
    assert placer.device == torch.device('cpu')
```

Where `make_small_placer` is a test helper that creates a minimal AnalyticalPlacer with 3 components and 2 nets (reuse existing test fixture if one exists, or create one).

- [ ] **Step 2: Run test to verify it fails**

```bash
cd scripts/kicad && uv run tests/test_analytical.py
```

Expected: FAIL — `AnalyticalPlacer` doesn't have a `device` attribute yet (it may already have one from the `__init__` signature — check. If it already has `device` parameter, this test may pass immediately. If so, skip to Step 4).

- [ ] **Step 3: Add device selection and tensor migration**

In `scripts/kicad/placer/analytical.py`, in `__init__`:

```python
# After line ~118 (end of parameter list), add device resolution:
if device is None:
    self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
else:
    self.device = device
```

Then move all tensor creation to use `self.device`. Find every `torch.tensor(...)`, `torch.zeros(...)`, `torch.full(...)` call in `__init__` and add `.to(self.device)`. Also move the WirelengthLSE, DensityFieldPenalty, BGAEscapePenalty, and NearConstraintPenalty modules:

```python
self._wl_term = WirelengthLSE(...).to(self.device)
self._density_term = DensityFieldPenalty(...).to(self.device)
# etc.
```

In `place()`, add synchronization before timing:

```python
# Before return (line ~529):
if self.device.type == 'cuda':
    torch.cuda.synchronize()
```

At the end of `place()`, move result back to CPU:

```python
positions_mm = positions_um.detach().cpu() / MM_TO_UM
return positions_mm
```

- [ ] **Step 4: Run test to verify it passes**

```bash
cd scripts/kicad && uv run tests/test_analytical.py
```

Expected: All tests pass on CPU. (GPU test runs automatically if CUDA available.)

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/analytical.py scripts/kicad/tests/test_analytical.py
git commit -m "feat(placer): GPU acceleration via PyTorch CUDA device selection"
```

---

### Task 3: Zone Supply Reduction in RUDY

**Files:**
- Modify: `scripts/kicad/placer/congestion.py`
- Test: `scripts/kicad/tests/test_congestion.py`

- [ ] **Step 1: Write test for zone supply mask**

Add to `scripts/kicad/tests/test_congestion.py`:

```python
def test_zone_supply_mask_reduces_supply():
    """Zone pads in a bin should reduce routing supply in that bin."""
    import torch
    rudy = RUDYEstimator(
        board_w_um=10000.0,  # 10mm
        board_h_um=10000.0,
        bin_size_mm=1.0,
    )
    # Place a zone pad at (5mm, 5mm) with 0.5mm radius
    zone_pads = [{'x_um': 5000.0, 'y_um': 5000.0, 'radius_um': 500.0}]
    rudy.set_zone_supply_mask(zone_pads, zone_clearance_factor=2.0)

    # The bin at (5, 5) should have reduced supply
    assert rudy.zone_supply_mask[5, 5] < 1.0
    # Bins far from zone pads should be unaffected
    assert rudy.zone_supply_mask[0, 0] == 1.0


def test_zone_supply_mask_clamps():
    """Zone supply mask should never go below 0.1."""
    import torch
    rudy = RUDYEstimator(
        board_w_um=2000.0,  # 2mm — very small board
        board_h_um=2000.0,
        bin_size_mm=1.0,
    )
    # Pack bin with zone pads
    zone_pads = [
        {'x_um': 500.0, 'y_um': 500.0, 'radius_um': 400.0},
        {'x_um': 1500.0, 'y_um': 500.0, 'radius_um': 400.0},
        {'x_um': 500.0, 'y_um': 1500.0, 'radius_um': 400.0},
        {'x_um': 1500.0, 'y_um': 1500.0, 'radius_um': 400.0},
    ]
    rudy.set_zone_supply_mask(zone_pads, zone_clearance_factor=2.0)
    assert rudy.zone_supply_mask.min() >= 0.1
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
cd scripts/kicad && uv run tests/test_congestion.py
```

Expected: FAIL — `RUDYEstimator` has no `set_zone_supply_mask` method.

- [ ] **Step 3: Implement zone supply mask**

In `scripts/kicad/placer/congestion.py`, add to `RUDYEstimator`:

```python
def set_zone_supply_mask(self, zone_pads: list[dict], zone_clearance_factor: float = 2.0) -> None:
    """Precompute per-bin supply reduction from zone-connected pads.

    Zone copper fills between pads, reducing available routing channels.
    Each pad with area A and clearance C blocks a circle of routing space.

    Parameters
    ----------
    zone_pads : list of dict
        Each dict has 'x_um', 'y_um', 'radius_um' (pad center + effective radius
        including clearance halo).
    zone_clearance_factor : float
        Multiplier: each mm^2 of zone pad blocks this many mm^2 of routing space.
    """
    import math
    mask = torch.ones(self.num_bins_y, self.num_bins_x, dtype=torch.float32)
    bs = self.bin_size_um

    for pad in zone_pads:
        px, py, pr = pad['x_um'], pad['y_um'], pad['radius_um']
        pad_area_um2 = math.pi * pr * pr
        bin_area_um2 = bs * bs

        # Find bins overlapping this pad's clearance circle
        col_lo = max(0, int((px - pr) / bs))
        col_hi = min(self.num_bins_x, int(math.ceil((px + pr) / bs)))
        row_lo = max(0, int((py - pr) / bs))
        row_hi = min(self.num_bins_y, int(math.ceil((py + pr) / bs)))

        for row in range(row_lo, row_hi):
            for col in range(col_lo, col_hi):
                bin_cx = (col + 0.5) * bs
                bin_cy = (row + 0.5) * bs
                dist = math.sqrt((bin_cx - px)**2 + (bin_cy - py)**2)
                if dist < pr + bs * 0.707:  # pad circle overlaps bin
                    zone_fill = pad_area_um2 / bin_area_um2
                    mask[row, col] -= zone_fill * zone_clearance_factor

    self.zone_supply_mask = mask.clamp(min=0.1, max=1.0)
```

Then modify `congestion_ratio()` to use the mask:

```python
def congestion_ratio(self, demand: Tensor) -> Tensor:
    effective_supply = self.supply_per_bin
    if hasattr(self, 'zone_supply_mask'):
        effective_supply = self.supply_per_bin * self.zone_supply_mask
    return demand / effective_supply
```

- [ ] **Step 4: Run tests**

```bash
cd scripts/kicad && uv run tests/test_congestion.py
```

Expected: All tests pass.

- [ ] **Step 5: Wire zone pads into the placer**

In `scripts/kicad/placer/analytical.py`, in `__init__`, after creating the RUDY estimator, add zone pad setup. Add a new parameter `zone_pads: list[dict] = None` to `__init__`:

```python
# After self._rudy = RUDYEstimator(...) (around line 210):
if zone_pads:
    self._rudy.set_zone_supply_mask(zone_pads, zone_clearance_factor=2.0)
```

In `scripts/kicad/layout_board.py`, in `phase_2_analytical()`, build the zone pad list from netlist data and pass it to the placer:

```python
# After building exclusion zones (line ~901), before creating AnalyticalPlacer:
from placer.netlist import POWER_NETS
zone_pads = []
for fp in fp_lookup.values():
    for pad in fp.pads:
        net_name = pad.net.name if hasattr(pad, 'net') and pad.net else ''
        if any(pn in net_name for pn in POWER_NETS):
            pad_x = pad.position.x / 1e6 - cfg.origin_x
            pad_y = pad.position.y / 1e6 - cfg.origin_y
            pad_r = max(pad.size.x, pad.size.y) / 2e6 + 0.15  # radius + clearance in mm
            zone_pads.append({
                'x_um': pad_x * 1000.0,
                'y_um': pad_y * 1000.0,
                'radius_um': pad_r * 1000.0,
            })
```

Then pass `zone_pads=zone_pads` to the AnalyticalPlacer constructor.

- [ ] **Step 6: Commit**

```bash
git add scripts/kicad/placer/congestion.py scripts/kicad/placer/analytical.py \
        scripts/kicad/layout_board.py scripts/kicad/tests/test_congestion.py
git commit -m "feat(placer): zone supply reduction in RUDY congestion estimator"
```

---

### Task 4: Fanout-Aware Placement (BGA Escape Corridors)

**Files:**
- Modify: `scripts/kicad/placer/bga.py`
- Modify: `scripts/kicad/placer/density_field.py`
- Modify: `scripts/kicad/placer/analytical.py`
- Test: `scripts/kicad/tests/test_bga.py`

- [ ] **Step 1: Write test for escape corridor computation**

Add to `scripts/kicad/tests/test_bga.py`:

```python
def test_compute_escape_corridors():
    """Escape corridors should be rectangles extending from BGA pads."""
    from placer.bga import compute_escape_corridors

    # 2x2 BGA grid, 0.5mm pitch, centered at (5, 5) mm
    pad_positions = [
        (4.75, 4.75), (5.25, 4.75),  # row 1
        (4.75, 5.25), (5.25, 5.25),  # row 2
    ]
    # All pads escape vertically (up for row 1, down for row 2)
    escape_dirs = ['up', 'up', 'down', 'down']

    corridors = compute_escape_corridors(
        pad_positions_mm=pad_positions,
        escape_directions=escape_dirs,
        track_width_mm=0.2,
        clearance_mm=0.15,
        exit_margin_mm=1.0,
    )

    assert len(corridors) == 4
    # Each corridor is (x1_mm, y1_mm, x2_mm, y2_mm)
    for c in corridors:
        assert len(c) == 4
        assert c[2] > c[0]  # x2 > x1
        assert c[3] > c[1]  # y2 > y1


def test_escape_corridor_dimensions():
    """Corridor width = track_width + 2*clearance, length = exit_margin."""
    from placer.bga import compute_escape_corridors

    corridors = compute_escape_corridors(
        pad_positions_mm=[(5.0, 5.0)],
        escape_directions=['up'],
        track_width_mm=0.2,
        clearance_mm=0.15,
        exit_margin_mm=1.0,
    )

    x1, y1, x2, y2 = corridors[0]
    width = x2 - x1
    height = y2 - y1
    assert abs(width - 0.5) < 0.01   # 0.2 + 2*0.15 = 0.5mm
    assert abs(height - 1.0) < 0.01  # exit_margin
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
cd scripts/kicad && uv run tests/test_bga.py
```

Expected: FAIL — `compute_escape_corridors` doesn't exist.

- [ ] **Step 3: Implement escape corridor computation**

In `scripts/kicad/placer/bga.py`, add:

```python
def compute_escape_corridors(
    pad_positions_mm: list[tuple[float, float]],
    escape_directions: list[str],
    track_width_mm: float = 0.2,
    clearance_mm: float = 0.15,
    exit_margin_mm: float = 1.0,
) -> list[tuple[float, float, float, float]]:
    """Compute BGA escape corridor rectangles.

    Each corridor extends from a pad in its escape direction.
    Width = track_width + 2 * clearance. Length = exit_margin.

    Parameters
    ----------
    pad_positions_mm : list of (x, y) in mm
    escape_directions : list of 'up', 'down', 'left', 'right'
    track_width_mm, clearance_mm : routing geometry
    exit_margin_mm : corridor length

    Returns
    -------
    list of (x1, y1, x2, y2) corridor rectangles in mm
    """
    half_w = (track_width_mm + 2 * clearance_mm) / 2
    corridors = []

    for (px, py), direction in zip(pad_positions_mm, escape_directions):
        if direction == 'up':
            corridors.append((px - half_w, py - exit_margin_mm, px + half_w, py))
        elif direction == 'down':
            corridors.append((px - half_w, py, px + half_w, py + exit_margin_mm))
        elif direction == 'left':
            corridors.append((px - exit_margin_mm, py - half_w, px, py + half_w))
        elif direction == 'right':
            corridors.append((px, py - half_w, px + exit_margin_mm, py + half_w))

    return corridors
```

- [ ] **Step 4: Run tests**

```bash
cd scripts/kicad && uv run tests/test_bga.py
```

Expected: PASS.

- [ ] **Step 5: Write test for soft exclusion in density field**

Add to `scripts/kicad/tests/test_density_field.py`:

```python
def test_add_soft_exclusions():
    """Soft exclusions reduce rho_target in a Gaussian around conflict points."""
    import torch
    from placer.density_field import DensityFieldPenalty

    density = DensityFieldPenalty(
        board_w_um=10000.0,
        board_h_um=10000.0,
        comp_widths_um=torch.tensor([500.0]),
        comp_heights_um=torch.tensor([500.0]),
        bin_size_mm=1.0,
        target_density=0.7,
    )

    initial_target = density.rho_target.clone()

    # Add soft exclusion at center (5mm, 5mm) with 3mm radius
    density.add_soft_exclusions([(5000.0, 5000.0, 3000.0)], scale=0.3)

    # Center bin should have reduced target
    center_y, center_x = 5, 5
    assert density.rho_target[center_y, center_x] < initial_target[center_y, center_x]

    # Corner bin should be unaffected (far from exclusion)
    assert density.rho_target[0, 0] == initial_target[0, 0]
```

- [ ] **Step 6: Run test to verify it fails**

```bash
cd scripts/kicad && uv run tests/test_density_field.py
```

Expected: FAIL — `add_soft_exclusions` doesn't exist.

- [ ] **Step 7: Implement soft exclusion**

In `scripts/kicad/placer/density_field.py`, add method to `DensityFieldPenalty`:

```python
def add_soft_exclusions(
    self,
    exclusions: list[tuple[float, float, float]],
    scale: float = 0.3,
) -> None:
    """Reduce rho_target with Gaussian falloff around exclusion points.

    Parameters
    ----------
    exclusions : list of (x_um, y_um, radius_um)
        Center and radius of each soft exclusion zone.
    scale : float
        Minimum multiplier at exclusion center (0.3 = reduce to 30%).
    """
    import math
    bs = self.bin_size_um

    for ex, ey, er in exclusions:
        sigma = er / 2.0  # Gaussian sigma = half the radius
        col_lo = max(0, int((ex - er * 2) / bs))
        col_hi = min(self.Mx, int(math.ceil((ex + er * 2) / bs)))
        row_lo = max(0, int((ey - er * 2) / bs))
        row_hi = min(self.My, int(math.ceil((ey + er * 2) / bs)))

        for row in range(row_lo, row_hi):
            for col in range(col_lo, col_hi):
                bin_cx = (col + 0.5) * bs
                bin_cy = (row + 0.5) * bs
                dist_sq = (bin_cx - ex)**2 + (bin_cy - ey)**2
                # Gaussian: 1.0 at distance, scale at center
                gaussian = math.exp(-dist_sq / (2.0 * sigma * sigma))
                factor = 1.0 - (1.0 - scale) * gaussian
                self.rho_target[row, col] *= factor
```

- [ ] **Step 8: Run tests**

```bash
cd scripts/kicad && uv run tests/test_density_field.py
```

Expected: PASS.

- [ ] **Step 9: Wire escape corridors into the placer**

In `scripts/kicad/placer/analytical.py`, in `__init__`, after creating the density field penalty and setting hard exclusions, add escape corridor soft exclusions. Add parameter `escape_corridors: list[tuple[float, float, float, float]] = None`:

```python
# After existing set_exclusion() calls (around line 225):
if escape_corridors:
    for x1, y1, x2, y2 in escape_corridors:
        cx_um = (x1 + x2) / 2 * MM_TO_UM
        cy_um = (y1 + y2) / 2 * MM_TO_UM
        radius_um = max(x2 - x1, y2 - y1) / 2 * MM_TO_UM
        self._density_term.add_soft_exclusions(
            [(cx_um, cy_um, radius_um)], scale=0.2
        )
```

In `scripts/kicad/layout_board.py`, in `phase_2_analytical()`, compute escape corridors and pass to the placer:

```python
# After BGA detection (line ~893), compute escape corridors:
from placer.bga import compute_escape_corridors

escape_corridors = []
for i, ref in enumerate(comp_refs):
    if ref in [r for r in comp_refs if comp_refs.index(r) in bga_indices]:
        fp = fp_lookup[ref]
        pad_positions = []
        for pad in fp.pads:
            px = pad.position.x / 1e6 - cfg.origin_x
            py = pad.position.y / 1e6 - cfg.origin_y
            pad_positions.append((px, py))
        # Vertical primary escape — same as bga_fanout.py config
        escape_dirs = ['up' if py < fp.position.y / 1e6 - cfg.origin_y else 'down'
                       for _, py in pad_positions]
        escape_corridors = compute_escape_corridors(
            pad_positions_mm=pad_positions,
            escape_directions=escape_dirs,
            track_width_mm=0.2,
            clearance_mm=0.15,
            exit_margin_mm=1.0,
        )
```

Then pass `escape_corridors=escape_corridors` to the AnalyticalPlacer constructor.

- [ ] **Step 10: Commit**

```bash
git add scripts/kicad/placer/bga.py scripts/kicad/placer/density_field.py \
        scripts/kicad/placer/analytical.py scripts/kicad/layout_board.py \
        scripts/kicad/tests/test_bga.py scripts/kicad/tests/test_density_field.py
git commit -m "feat(placer): fanout-aware placement via BGA escape corridor soft exclusions"
```

---

### Task 5: Per-Net HPWL Weights in Wirelength Term

**Files:**
- Modify: `scripts/kicad/placer/wl.py`
- Test: `scripts/kicad/tests/test_wl.py`

- [ ] **Step 1: Write test for per-net weights**

Add to `scripts/kicad/tests/test_wl.py`:

```python
def test_per_net_weights():
    """Per-net weight of 3.0 should triple the loss contribution of that net."""
    import torch
    from placer.wl import WirelengthLSE

    # 2 nets, 2 pins each, 2 components
    pin_comp_idx = torch.tensor([[0, 1], [0, 1]], dtype=torch.int64)
    pin_offset_x = torch.zeros(2, 2)
    pin_offset_y = torch.zeros(2, 2)
    net_mask = torch.ones(2, 2, dtype=torch.bool)

    wl = WirelengthLSE(
        pin_comp_idx=pin_comp_idx,
        pin_offset_x=pin_offset_x,
        pin_offset_y=pin_offset_y,
        net_mask=net_mask,
        gamma=1.0,
        board_dim_um=(10000.0, 10000.0),
    )

    positions = torch.tensor([[1000.0, 1000.0], [5000.0, 5000.0]], requires_grad=True)

    # Uniform weights
    loss_uniform = wl(positions).item()

    # Weight net 0 at 3x
    wl.set_net_weights(torch.tensor([3.0, 1.0]))
    loss_weighted = wl(positions).item()

    # Weighted loss should be higher than uniform (net 0 contributes 3x)
    assert loss_weighted > loss_uniform


def test_default_net_weights_are_ones():
    """Without explicit weights, all nets should have weight 1.0."""
    import torch
    from placer.wl import WirelengthLSE

    pin_comp_idx = torch.tensor([[0, 1]], dtype=torch.int64)
    pin_offset_x = torch.zeros(1, 2)
    pin_offset_y = torch.zeros(1, 2)
    net_mask = torch.ones(1, 2, dtype=torch.bool)

    wl = WirelengthLSE(
        pin_comp_idx=pin_comp_idx,
        pin_offset_x=pin_offset_x,
        pin_offset_y=pin_offset_y,
        net_mask=net_mask,
        gamma=1.0,
        board_dim_um=(10000.0, 10000.0),
    )

    assert hasattr(wl, 'net_weights')
    assert wl.net_weights.shape == (1,)
    assert wl.net_weights[0].item() == 1.0
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cd scripts/kicad && uv run tests/test_wl.py
```

Expected: FAIL — `set_net_weights` doesn't exist, `net_weights` attribute missing.

- [ ] **Step 3: Implement per-net weights**

In `scripts/kicad/placer/wl.py`, in `WirelengthLSE.__init__`, add:

```python
# After existing register_buffer calls (around line 56):
self.register_buffer("net_weights", torch.ones(pin_comp_idx.shape[0], dtype=torch.float32))
```

Add method:

```python
def set_net_weights(self, weights: Tensor) -> None:
    """Set per-net HPWL weight multipliers.

    Parameters
    ----------
    weights : Tensor, shape (num_nets,)
        Weight per net. Default is 1.0 for all nets.
    """
    self.net_weights = weights.to(self.net_weights.device)
```

In `forward()`, multiply per-net loss before summing (after the line that computes `wl_per_net`):

```python
wl_per_net = (1.0 / gamma) * (lse_px + lse_nx + lse_py + lse_ny)
wl_per_net = wl_per_net * self.net_weights  # per-net weight multiplier
total = wl_per_net.sum()
```

- [ ] **Step 4: Run tests**

```bash
cd scripts/kicad && uv run tests/test_wl.py
```

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/wl.py scripts/kicad/tests/test_wl.py
git commit -m "feat(placer): per-net HPWL weights for routing feedback"
```

---

### Task 6: Routing Feedback Extraction

**Files:**
- Create: `scripts/kicad/routing_feedback.py`
- Test: `scripts/kicad/tests/test_routing_feedback.py`

- [ ] **Step 1: Write test for feedback extraction from DRC JSON**

Create `scripts/kicad/tests/test_routing_feedback.py`:

```python
# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for routing feedback extraction."""
import json
import tempfile
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from routing_feedback import extract_feedback, load_feedback


def test_extract_failed_nets_from_router_json():
    """Failed nets extracted from router JSON_SUMMARY."""
    router_summary = {
        "failed_single": ["CSI_D0P", "DDC_SDA", "HDMID0N"],
        "failed_multipoint": [
            {"net_name": "GND", "failed_pads": [
                {"component_ref": "U5", "pad_number": "A2", "x": 112.8, "y": 62.3}
            ]}
        ],
    }
    feedback = extract_feedback(
        router_summaries=[router_summary],
        drc_shorts=[],
        previous_net_weights={},
        density_bin_size_mm=1.0,
        board_w_mm=120.0,
        board_h_mm=92.0,
    )

    assert "CSI_D0P" in feedback["failed_net_weights"]
    assert "DDC_SDA" in feedback["failed_net_weights"]
    assert feedback["failed_net_weights"]["CSI_D0P"] == 3.0


def test_net_weight_capping():
    """Net weights cap at 5.0 after repeated failures."""
    feedback = extract_feedback(
        router_summaries=[{"failed_single": ["CSI_D0P"], "failed_multipoint": []}],
        drc_shorts=[],
        previous_net_weights={"CSI_D0P": 3.0},  # already failed once
        density_bin_size_mm=1.0,
        board_w_mm=120.0,
        board_h_mm=92.0,
    )
    # 3.0 * 3.0 = 9.0, capped to 5.0
    assert feedback["failed_net_weights"]["CSI_D0P"] == 5.0


def test_zone_conflicts_from_drc_shorts():
    """DRC shorts produce zone conflict soft exclusions."""
    drc_shorts = [
        {"description": "Items shorting two nets (nets ETH_TXP and GND)",
         "items": [{"pos": {"x": 150.0, "y": 80.0}}]}
    ]
    feedback = extract_feedback(
        router_summaries=[{"failed_single": [], "failed_multipoint": []}],
        drc_shorts=drc_shorts,
        previous_net_weights={},
        density_bin_size_mm=1.0,
        board_w_mm=120.0,
        board_h_mm=92.0,
    )

    assert len(feedback["zone_conflicts"]) >= 1
    x, y, r = feedback["zone_conflicts"][0]
    assert abs(x - 150.0) < 0.01
    assert abs(y - 80.0) < 0.01
    assert r >= 3.0  # minimum 3mm radius


def test_save_and_load_feedback():
    """Feedback round-trips through JSON."""
    feedback = {
        "failed_net_weights": {"CSI_D0P": 3.0},
        "congestion_bins": [[5, 5, 2.0]],
        "zone_conflicts": [[150.0, 80.0, 4.0]],
    }
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False, mode="w") as f:
        json.dump(feedback, f)
        path = f.name

    loaded = load_feedback(path)
    assert loaded["failed_net_weights"]["CSI_D0P"] == 3.0
    assert len(loaded["zone_conflicts"]) == 1
    os.unlink(path)
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cd scripts/kicad && uv run tests/test_routing_feedback.py
```

Expected: FAIL — `routing_feedback` module doesn't exist.

- [ ] **Step 3: Implement routing feedback extraction**

Create `scripts/kicad/routing_feedback.py`:

```python
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Extract routing feedback from DRC and router results for placement iteration."""
import json
import math


def extract_feedback(
    router_summaries: list[dict],
    drc_shorts: list[dict],
    previous_net_weights: dict[str, float],
    density_bin_size_mm: float,
    board_w_mm: float,
    board_h_mm: float,
    net_weight_multiplier: float = 3.0,
    net_weight_cap: float = 5.0,
    zone_conflict_radius_mm: float = 4.0,
) -> dict:
    """Extract feedback from routing results for the next placement round.

    Parameters
    ----------
    router_summaries : list of JSON_SUMMARY dicts from route.py/route_diff.py
    drc_shorts : list of DRC violation dicts with type=='shorting_items'
    previous_net_weights : net weights from previous round (for capping)
    density_bin_size_mm : bin size for congestion grid
    board_w_mm, board_h_mm : board dimensions
    net_weight_multiplier : weight increase per failure (default 3.0)
    net_weight_cap : maximum net weight (default 5.0)
    zone_conflict_radius_mm : radius for soft exclusions around shorts

    Returns
    -------
    dict with keys:
        'failed_net_weights': {net_name: weight}
        'congestion_bins': [[x_bin, y_bin, severity], ...]
        'zone_conflicts': [[x_mm, y_mm, radius_mm], ...]
    """
    # 5a: Failed net weights
    failed_nets = set()
    failed_pad_positions = []

    for summary in router_summaries:
        for net_name in summary.get("failed_single", []):
            failed_nets.add(net_name)
        for mp in summary.get("failed_multipoint", []):
            net_name = mp.get("net_name", "")
            if net_name:
                failed_nets.add(net_name)
            for pad in mp.get("failed_pads", []):
                x, y = pad.get("x", 0), pad.get("y", 0)
                if x and y:
                    failed_pad_positions.append((x, y))

    net_weights = {}
    for net in failed_nets:
        prev = previous_net_weights.get(net, 1.0)
        net_weights[net] = min(prev * net_weight_multiplier, net_weight_cap)

    # 5b: Congestion bins from failed pad positions
    num_bins_x = int(math.ceil(board_w_mm / density_bin_size_mm))
    num_bins_y = int(math.ceil(board_h_mm / density_bin_size_mm))
    congestion_bins = []

    for x, y in failed_pad_positions:
        bx = min(int(x / density_bin_size_mm), num_bins_x - 1)
        by = min(int(y / density_bin_size_mm), num_bins_y - 1)
        congestion_bins.append([bx, by, 2.0])  # severity 2.0 = overcongested

    # 5c: Zone-pad conflict soft exclusions from DRC shorts
    zone_conflicts = []
    seen_positions = set()

    for short in drc_shorts:
        for item in short.get("items", []):
            pos = item.get("pos", {})
            x, y = pos.get("x", 0), pos.get("y", 0)
            if x and y:
                # Deduplicate nearby positions (within 1mm)
                key = (round(x), round(y))
                if key not in seen_positions:
                    seen_positions.add(key)
                    zone_conflicts.append([x, y, zone_conflict_radius_mm])

    return {
        "failed_net_weights": net_weights,
        "congestion_bins": congestion_bins,
        "zone_conflicts": zone_conflicts,
    }


def load_feedback(path: str) -> dict:
    """Load feedback from JSON file."""
    with open(path) as f:
        return json.load(f)


def save_feedback(feedback: dict, path: str) -> None:
    """Save feedback to JSON file."""
    with open(path, "w") as f:
        json.dump(feedback, f, indent=2)
```

- [ ] **Step 4: Run tests**

```bash
cd scripts/kicad && uv run tests/test_routing_feedback.py
```

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/routing_feedback.py scripts/kicad/tests/test_routing_feedback.py
git commit -m "feat: routing feedback extraction — failed nets, congestion, zone conflicts"
```

---

### Task 7: Feedback Consumption in Analytical Placer

**Files:**
- Modify: `scripts/kicad/placer/analytical.py`
- Modify: `scripts/kicad/layout_board.py`

- [ ] **Step 1: Add feedback loading to AnalyticalPlacer**

In `scripts/kicad/placer/analytical.py`, add parameter `routing_feedback: dict = None` to `__init__`. After creating all penalty terms, apply feedback:

```python
# After all penalty term initialization (around line 230):
if routing_feedback:
    # 5a: Per-net HPWL weights
    net_weights_dict = routing_feedback.get("failed_net_weights", {})
    if net_weights_dict and hasattr(self._wl_term, 'set_net_weights'):
        # net_names stored during WL term init (from netlist.build_tensors)
        net_names = self._net_names  # list[str], set in __init__ from tensors["net_names"]
        weights = torch.ones(len(net_names), device=self.device)
        for i, name in enumerate(net_names):
            if name in net_weights_dict:
                weights[i] = net_weights_dict[name]
        self._wl_term.set_net_weights(weights)
        boosted = sum(1 for w in weights if w > 1.0)
        print(f"  Routing feedback: {boosted} nets with increased HPWL weight")

    # 5b: Congestion bins → modulate density target
    congestion_bins = routing_feedback.get("congestion_bins", [])
    if congestion_bins:
        cong_map = torch.ones(self._density_term.My, self._density_term.Mx,
                              device=self.device)
        bs_mm = routing_feedback.get("bin_size_mm", 1.0)
        for bx, by, severity in congestion_bins:
            if 0 <= by < cong_map.shape[0] and 0 <= bx < cong_map.shape[1]:
                cong_map[by, bx] = max(cong_map[by, bx], severity)
        self._density_term.modulate_target(cong_map)
        print(f"  Routing feedback: {len(congestion_bins)} congestion bins applied")

    # 5c: Zone conflict soft exclusions
    zone_conflicts = routing_feedback.get("zone_conflicts", [])
    if zone_conflicts:
        exclusions_um = [(x * 1000.0, y * 1000.0, r * 1000.0)
                         for x, y, r in zone_conflicts]
        self._density_term.add_soft_exclusions(exclusions_um, scale=0.3)
        print(f"  Routing feedback: {len(zone_conflicts)} zone conflict exclusions")
```

- [ ] **Step 2: Wire feedback into layout_board.py**

In `scripts/kicad/layout_board.py`, in `phase_2_analytical()`, add feedback parameter and pass through:

```python
# Modify function signature (line 821):
def phase_2_analytical(board, fp_lookup, constraints, cfg, state, placed,
                       fp_sizes, fp_offsets, netlist, component_heights,
                       routing_feedback=None):
```

Then pass `routing_feedback=routing_feedback` to the AnalyticalPlacer constructor.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/placer/analytical.py scripts/kicad/layout_board.py
git commit -m "feat(placer): consume routing feedback — net weights, congestion, zone conflicts"
```

---

### Task 8: Iteration Loop Orchestrator

**Files:**
- Create: `scripts/kicad/iterate.py`
- Modify: `mise.toml`

- [ ] **Step 1: Create iterate.py**

Create `scripts/kicad/iterate.py`:

```python
#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Placement-routing iteration loop.

Runs placement → routing → DRC → feedback extraction in a loop until
DRC violations stop improving. Orchestrates independent tools via
subprocess calls and JSON feedback files.
"""
import json
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HARDWARE = os.path.join(ROOT, "hardware")
FEEDBACK_PATH = "/tmp/routing_feedback.json"
MAX_ROUNDS = 5


def run_placement(feedback_path: str = None) -> int:
    """Run layout_board.py with optional routing feedback."""
    cmd = ["mise", "run", "kicad:layout"]
    env = os.environ.copy()
    if feedback_path and os.path.exists(feedback_path):
        env["ROUTING_FEEDBACK"] = feedback_path
    result = subprocess.run(cmd, cwd=ROOT, env=env)
    return result.returncode


def run_routing() -> int:
    """Run the full 6-step routing pipeline."""
    result = subprocess.run(["mise", "run", "kicad:route:auto"], cwd=ROOT)
    return result.returncode


def run_drc() -> dict:
    """Run DRC and return parsed results."""
    pcb = os.path.join(HARDWARE, "kvm-carrier-routed.kicad_pcb")
    drc_json = "/tmp/iterate_drc.json"

    subprocess.run([
        "kicad-cli", "pcb", "drc", pcb,
        "--format", "json", "--refill-zones",
        "--output", drc_json,
    ], capture_output=True)

    with open(drc_json) as f:
        return json.load(f)


def count_violations(drc: dict) -> int:
    """Count actionable violations (shorts + clearance + unconnected)."""
    violations = drc.get("violations", [])
    shorts = sum(1 for v in violations if v.get("type") == "shorting_items")
    clearance = sum(1 for v in violations if v.get("type") == "clearance")
    unconnected = len(drc.get("unconnected_items", []))
    return shorts + clearance + unconnected


def extract_and_save_feedback(drc: dict, router_log: str, previous_feedback: dict) -> dict:
    """Parse routing results and DRC into feedback JSON."""
    sys.path.insert(0, os.path.join(ROOT, "scripts", "kicad"))
    from routing_feedback import extract_feedback, save_feedback

    # Parse router JSON summaries from log
    router_summaries = []
    for line in router_log.split("\n"):
        if line.strip().startswith("JSON_SUMMARY:"):
            try:
                summary = json.loads(line.strip().split("JSON_SUMMARY: ", 1)[1])
                router_summaries.append(summary)
            except (json.JSONDecodeError, IndexError):
                pass

    # Extract DRC shorts
    drc_shorts = [v for v in drc.get("violations", [])
                  if v.get("type") == "shorting_items"]

    # Previous net weights
    prev_weights = previous_feedback.get("failed_net_weights", {}) if previous_feedback else {}

    feedback = extract_feedback(
        router_summaries=router_summaries,
        drc_shorts=drc_shorts,
        previous_net_weights=prev_weights,
        density_bin_size_mm=1.0,
        board_w_mm=120.0,
        board_h_mm=92.0,
    )

    save_feedback(feedback, FEEDBACK_PATH)
    return feedback


def save_round(round_num: int) -> None:
    """Snapshot the current round's board files."""
    for suffix in ["fanout", "routed"]:
        src = os.path.join(HARDWARE, f"kvm-carrier-{suffix}.kicad_pcb")
        dst = os.path.join(HARDWARE, f"kvm-carrier-{suffix}-round{round_num}.kicad_pcb")
        if os.path.exists(src):
            shutil.copy2(src, dst)


def restore_round(round_num: int) -> None:
    """Restore a previous round's board files as the final output."""
    for suffix in ["fanout", "routed"]:
        src = os.path.join(HARDWARE, f"kvm-carrier-{suffix}-round{round_num}.kicad_pcb")
        dst = os.path.join(HARDWARE, f"kvm-carrier-{suffix}.kicad_pcb")
        if os.path.exists(src):
            shutil.copy2(src, dst)


def cleanup_rounds() -> None:
    """Remove round snapshot files."""
    for f in os.listdir(HARDWARE):
        if "-round" in f and f.endswith(".kicad_pcb"):
            os.remove(os.path.join(HARDWARE, f))


def main():
    best_violations = float("inf")
    best_round = -1
    feedback = None

    for round_num in range(MAX_ROUNDS):
        print(f"\n{'='*60}")
        print(f"=== Round {round_num + 1}/{MAX_ROUNDS} ===")
        print(f"{'='*60}")

        # Place
        print(f"\n--- Placement (round {round_num + 1}) ---")
        rc = run_placement(FEEDBACK_PATH if feedback else None)
        if rc != 0:
            print(f"WARNING: Placement returned {rc}")

        # Route
        print(f"\n--- Routing (round {round_num + 1}) ---")
        # Capture routing output for JSON_SUMMARY parsing
        result = subprocess.run(
            ["mise", "run", "kicad:route:auto"],
            cwd=ROOT, capture_output=True, text=True,
        )
        router_log = result.stdout + result.stderr

        # Evaluate
        print(f"\n--- DRC (round {round_num + 1}) ---")
        drc = run_drc()
        violations = count_violations(drc)
        total = len(drc.get("violations", []))
        unconnected = len(drc.get("unconnected_items", []))
        shorts = sum(1 for v in drc.get("violations", [])
                     if v.get("type") == "shorting_items")

        print(f"  Shorts: {shorts}, Unconnected: {unconnected}, Total: {total}")
        print(f"  Actionable violations: {violations} (best: {best_violations})")

        # Convergence check
        if violations >= best_violations:
            print(f"\n  No improvement (was {best_violations}). Restoring round {best_round + 1}.")
            restore_round(best_round)
            break

        best_violations = violations
        best_round = round_num
        save_round(round_num)

        # Extract feedback
        feedback = extract_and_save_feedback(drc, router_log, feedback)
        boosted = len(feedback.get("failed_net_weights", {}))
        conflicts = len(feedback.get("zone_conflicts", []))
        print(f"  Feedback: {boosted} failed nets, {conflicts} zone conflicts")

    else:
        print(f"\n  Reached max rounds ({MAX_ROUNDS}).")

    # Cleanup
    cleanup_rounds()
    if os.path.exists(FEEDBACK_PATH):
        os.remove(FEEDBACK_PATH)

    print(f"\n{'='*60}")
    print(f"=== DONE: Best result from round {best_round + 1} ===")
    print(f"=== Actionable violations: {best_violations} ===")
    print(f"{'='*60}")


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Update layout_board.py to read ROUTING_FEEDBACK env var**

In `scripts/kicad/layout_board.py`, in the main function (where `phase_2_analytical` is called), load feedback from the environment variable:

```python
# Before calling phase_2_analytical (around line 1327):
routing_feedback = None
feedback_path = os.environ.get("ROUTING_FEEDBACK")
if feedback_path and os.path.exists(feedback_path):
    import json
    with open(feedback_path) as f:
        routing_feedback = json.load(f)
    print(f"  Loaded routing feedback from {feedback_path}")

# Pass to phase_2_analytical:
phase_2_analytical(board, fp_lookup, constraints, cfg, state, placed,
                   fp_sizes, fp_offsets, netlist, component_heights,
                   routing_feedback=routing_feedback)
```

- [ ] **Step 3: Add mise task**

In `mise.toml`, add the iteration task:

```toml
[tasks."kicad:iterate"]
description = "Placement-routing iteration loop (converges to best DRC)"
run = """
#!/usr/bin/env bash
set -euo pipefail
cd "{{config_root}}/scripts/kicad"
uv run iterate.py
"""
```

- [ ] **Step 4: Test the loop runs**

```bash
mise run kicad:iterate
```

Expected: Runs round 1 (place → route → DRC), extracts feedback, runs round 2 with feedback. Stops when violations stop improving. Total time: ~2-5 minutes depending on rounds.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/iterate.py scripts/kicad/layout_board.py mise.toml
git commit -m "feat: placement-routing iteration loop with convergence check"
```

---

### Task 9: Integration Test — Full Pipeline

**Files:**
- No new files — this is a validation step

- [ ] **Step 1: Run the full iteration pipeline**

```bash
mise run kicad:iterate
```

Expected output structure:
```
=== Round 1/5 ===
--- Placement (round 1) ---
...
--- Routing (round 1) ---
...
--- DRC (round 1) ---
  Shorts: ~50-70, Unconnected: ~40-60, Total: ~250-350
  Feedback: N failed nets, M zone conflicts

=== Round 2/5 ===
--- Placement (round 2) ---
  Loaded routing feedback from /tmp/routing_feedback.json
  Routing feedback: N nets with increased HPWL weight
  Routing feedback: M zone conflict exclusions
...
--- DRC (round 2) ---
  Shorts: ~20-40, Unconnected: ~20-30
  (improvement over round 1)

=== Round 3/5 ===
  ...possibly no improvement → restores round 2

=== DONE: Best result from round 2 ===
```

- [ ] **Step 2: Run final DRC and check success criteria**

```bash
ROOT=/mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
kicad-cli pcb drc "$ROOT/hardware/kvm-carrier-routed.kicad_pcb" \
  --format json --refill-zones --output /tmp/final-drc.json 2>&1
```

Check:
- Shorts <10 (non-BGA)
- Unconnected <10 (non-BGA)
- All signal nets connected (CSI_D0, DDC_SDA, HDMID0N, AVDD33_FILT)

- [ ] **Step 3: Render and commit final result**

```bash
mise run kicad:render

git add hardware/kvm-carrier.kicad_pcb hardware/kvm-carrier-routed.kicad_pcb \
        hardware/kvm-carrier-fanout.kicad_pcb
git commit -m "feat(routing): placement-routing co-optimization — converged result

Iterative placement-routing loop with zone-aware RUDY, fanout-aware
placement, and routing feedback. Board widened 110→120mm.

DRC: <result summary>
Rounds: <N rounds to convergence>"
```

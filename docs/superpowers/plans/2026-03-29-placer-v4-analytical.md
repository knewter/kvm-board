# Placer V4: Analytical Placement Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the greedy per-group placer with GPU-accelerated analytical placement (DREAMPlace-style Nesterov gradient descent) that optimizes all component positions simultaneously using differentiable HPWL, electric-field density, RUDY congestion modulation, BGA escape penalty, and near-constraint penalty.

**Architecture:** All N movable component positions are a `(N, 2)` PyTorch tensor optimized via Nesterov momentum. Five loss terms (HPWL, density, congestion, BGA escape, near-constraint) compute differentiable objectives. Density uses 2D FFT Poisson solve. RUDY modulates density targets non-differentiably. Internal units are microns for γ scaling parity with DREAMPlace. Rotations handled by outer loop. Post-optimization legalization via existing push-apart resolver.

**Tech Stack:** Python 3.12+, PyTorch (CUDA optional), uv, kipy (KiCad IPC), pytest

**Spec:** `docs/superpowers/specs/2026-03-28-placer-v4-analytical-design.md`

**Working directory:** `scripts/kicad/`

**Test runner:** `cd scripts/kicad && uv run --with torch pytest tests/ -v`

---

## File Structure

```
scripts/kicad/
├── placer/
│   ├── analytical.py       # CREATE — optimization engine (Nesterov loop, γ/w_dn scheduling, rotation search)
│   ├── wl.py               # CREATE — log-sum-exp HPWL (PyTorch Module)
│   ├── density_field.py    # CREATE — electric-field density + FFT Poisson solve (PyTorch Module)
│   ├── congestion.py       # CREATE — RUDY congestion estimator (non-differentiable, modulates density)
│   ├── bga.py              # CREATE — BGA escape penalty (PyTorch Module)
│   ├── near_penalty.py     # CREATE — near-constraint penalty (PyTorch Module)
│   ├── netlist.py          # MODIFY — add build_tensors() for PyTorch index structures
│   ├── occupied.py         # KEEP
│   ├── legalize.py         # KEEP
│   ├── edge.py             # KEEP
│   ├── near.py             # KEEP (post-legalization fallback)
│   ├── silkscreen.py       # KEEP
│   ├── verify.py           # KEEP
│   ├── feasible.py         # DELETE (after V4 is working)
│   ├── density.py          # DELETE (replaced by density_field.py)
│   ├── groups.py           # DELETE (all components placed simultaneously)
│   └── regions.py          # SIMPLIFY (zone hints → initial position biases only)
├── board_config.py         # MODIFY — add analytical placement config fields
├── layout_board.py         # MODIFY — Phase 2 calls analytical.place()
├── constraints.py          # KEEP (unchanged)
└── tests/
    ├── test_wl.py           # CREATE
    ├── test_density_field.py # CREATE
    ├── test_congestion.py   # CREATE
    ├── test_bga.py          # CREATE
    ├── test_near_penalty.py # CREATE
    ├── test_analytical.py   # CREATE — integration test
    └── (existing tests unchanged)
```

---

### Task 1: Board Config Extensions

**Files:**
- Modify: `scripts/kicad/board_config.py`

Add analytical placement configuration fields to `BoardConfig`.

- [ ] **Step 1: Add config fields**

Add after the existing `legalization_stall_window` field:

```python
    # Analytical placement (V4)
    analytical_max_iterations: int = 3000
    analytical_gamma_step: int = 200        # iterations between γ doublings
    analytical_target_overflow: float = 0.10
    analytical_density_bin_size: float = 1.0  # mm
    analytical_rudy_interval: int = 50       # iterations between RUDY updates
    analytical_hpwl_weight: float = 1.0
    analytical_density_weight: float = 0.01  # initial, adjusted by overflow feedback
    analytical_bga_weight: float = 0.5
    analytical_near_weight: float = 1.0
    analytical_rotation_rounds: int = 3
    analytical_nesterov_lr: float = 0.01     # learning rate (in micron-space)
    analytical_nesterov_momentum: float = 0.9
```

- [ ] **Step 2: Run existing tests**

Run: `cd scripts/kicad && uv run pytest tests/test_board_config.py -v`
Expected: PASS (new fields have defaults)

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/board_config.py
git commit -m "feat(placer): add analytical placement config fields to BoardConfig"
```

---

### Task 2: Netlist Tensor Builder

**Files:**
- Modify: `scripts/kicad/placer/netlist.py`
- Create: `scripts/kicad/tests/test_netlist_tensors.py`

Extend `Netlist` to build PyTorch index tensors for efficient vectorized HPWL computation.

- [ ] **Step 1: Write failing test**

```python
# tests/test_netlist_tensors.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.netlist import Netlist, NetInfo


class TestNetlistTensors:
    def _make_netlist(self):
        """3-component, 2-net test netlist."""
        nl = Netlist()
        nl.nets["CLK"] = NetInfo(name="CLK", pads=[
            ("U1", 10.0, 20.0), ("U2", 30.0, 20.0),
        ])
        nl.nets["DATA"] = NetInfo(name="DATA", pads=[
            ("U1", 12.0, 22.0), ("U3", 50.0, 40.0), ("U2", 32.0, 22.0),
        ])
        nl.ref_nets = {"U1": {"CLK", "DATA"}, "U2": {"CLK", "DATA"}, "U3": {"DATA"}}
        nl.ref_positions = {"U1": (10, 20), "U2": (30, 20), "U3": (50, 40)}
        return nl

    def test_build_tensors_shapes(self):
        nl = self._make_netlist()
        ref_order = ["U1", "U2", "U3"]
        t = nl.build_tensors(ref_order, device=torch.device("cpu"))
        # 2 nets, max 3 pins per net
        assert t["pin_comp_idx"].shape[0] == 2    # num_nets
        assert t["pin_offset_x"].shape[0] == 2    # num_nets
        assert t["net_mask"].shape[0] == 2         # num_nets
        assert t["net_names"] == ["CLK", "DATA"]

    def test_build_tensors_pin_mapping(self):
        nl = self._make_netlist()
        ref_order = ["U1", "U2", "U3"]
        t = nl.build_tensors(ref_order, device=torch.device("cpu"))
        # CLK net: pins from U1 (idx 0) and U2 (idx 1)
        clk_idx = t["net_names"].index("CLK")
        comp_idxs = t["pin_comp_idx"][clk_idx]
        mask = t["net_mask"][clk_idx]
        active_idxs = comp_idxs[mask].tolist()
        assert 0 in active_idxs  # U1
        assert 1 in active_idxs  # U2

    def test_excludes_power_nets(self):
        nl = self._make_netlist()
        nl.nets["GND"] = NetInfo(name="GND", pads=[("U1", 10, 20), ("U2", 30, 20)])
        nl.ref_nets["U1"].add("GND")
        nl.ref_nets["U2"].add("GND")
        ref_order = ["U1", "U2", "U3"]
        t = nl.build_tensors(ref_order, device=torch.device("cpu"))
        assert "GND" not in t["net_names"]

    def test_pad_offsets_relative_to_component(self):
        nl = self._make_netlist()
        ref_order = ["U1", "U2", "U3"]
        t = nl.build_tensors(ref_order, device=torch.device("cpu"))
        # U1 is at (10, 20). Its CLK pad is at (10, 20) → offset (0, 0)
        # Its DATA pad is at (12, 22) → offset (2, 2)
        data_idx = t["net_names"].index("DATA")
        # Find U1's pin in DATA net
        mask = t["net_mask"][data_idx]
        comp_idxs = t["pin_comp_idx"][data_idx][mask]
        offsets_x = t["pin_offset_x"][data_idx][mask]
        offsets_y = t["pin_offset_y"][data_idx][mask]
        u1_positions = (comp_idxs == 0).nonzero(as_tuple=True)[0]
        if len(u1_positions) > 0:
            dx = offsets_x[u1_positions[0]].item()
            dy = offsets_y[u1_positions[0]].item()
            assert abs(dx - 2.0) < 0.01  # pad at x=12, comp at x=10 → offset 2
            assert abs(dy - 2.0) < 0.01
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_netlist_tensors.py -v`
Expected: FAIL — `build_tensors` not defined

- [ ] **Step 3: Implement build_tensors**

Add to `Netlist` class in `placer/netlist.py`:

```python
    POWER_NETS = frozenset({'GND', '+3V3', '+1V2', '+1V8', '+2V5', '+5V', 'HDMI_5V'})

    def build_tensors(self, ref_order: list[str], device=None):
        """Build PyTorch index tensors for vectorized HPWL computation.

        Args:
            ref_order: ordered list of component refs. Index i in this list
                       corresponds to row i in the position tensor.
            device: torch device ('cpu' or 'cuda')

        Returns:
            dict with:
                pin_comp_idx: (num_nets, max_pins) int64 — component index per pin
                pin_offset_x: (num_nets, max_pins) float32 — pad x offset from comp center
                pin_offset_y: (num_nets, max_pins) float32 — pad y offset from comp center
                net_mask: (num_nets, max_pins) bool — which entries are valid
                net_names: list[str] — net name per row
        """
        import torch

        if device is None:
            device = torch.device('cpu')

        ref_to_idx = {ref: i for i, ref in enumerate(ref_order)}

        # Filter to signal nets with ≥2 pins on components in ref_order
        signal_nets = []
        for name, net in self.nets.items():
            if name in self.POWER_NETS:
                continue
            pins_in_order = [(ref, px, py) for ref, px, py in net.pads if ref in ref_to_idx]
            if len(pins_in_order) >= 2:
                signal_nets.append((name, pins_in_order))

        if not signal_nets:
            empty = torch.zeros((0, 0), device=device)
            return {"pin_comp_idx": empty.long(), "pin_offset_x": empty,
                    "pin_offset_y": empty, "net_mask": empty.bool(), "net_names": []}

        num_nets = len(signal_nets)
        max_pins = max(len(pins) for _, pins in signal_nets)

        pin_comp_idx = torch.zeros((num_nets, max_pins), dtype=torch.long, device=device)
        pin_offset_x = torch.zeros((num_nets, max_pins), dtype=torch.float32, device=device)
        pin_offset_y = torch.zeros((num_nets, max_pins), dtype=torch.float32, device=device)
        net_mask = torch.zeros((num_nets, max_pins), dtype=torch.bool, device=device)
        net_names = []

        for ni, (name, pins) in enumerate(signal_nets):
            net_names.append(name)
            for pi, (ref, pad_x, pad_y) in enumerate(pins):
                comp_idx = ref_to_idx[ref]
                comp_x, comp_y = self.ref_positions.get(ref, (0, 0))
                pin_comp_idx[ni, pi] = comp_idx
                pin_offset_x[ni, pi] = pad_x - comp_x
                pin_offset_y[ni, pi] = pad_y - comp_y
                net_mask[ni, pi] = True

        return {
            "pin_comp_idx": pin_comp_idx,
            "pin_offset_x": pin_offset_x,
            "pin_offset_y": pin_offset_y,
            "net_mask": net_mask,
            "net_names": net_names,
        }
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_netlist_tensors.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/netlist.py scripts/kicad/tests/test_netlist_tensors.py
git commit -m "feat(placer): netlist tensor builder for vectorized HPWL"
```

---

### Task 3: Log-Sum-Exp HPWL Module

**Files:**
- Create: `scripts/kicad/placer/wl.py`
- Create: `scripts/kicad/tests/test_wl.py`

The core wirelength term. A PyTorch Module that computes differentiable HPWL via log-sum-exp over all signal nets simultaneously.

- [ ] **Step 1: Write failing test**

```python
# tests/test_wl.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.wl import WirelengthLSE


class TestWirelengthLSE:
    def _make_simple(self):
        """2 nets, 3 components. Net0: comp0↔comp1, Net1: comp0↔comp1↔comp2."""
        pin_comp_idx = torch.tensor([[0, 1, 0], [0, 1, 2]], dtype=torch.long)
        pin_offset_x = torch.zeros(2, 3)
        pin_offset_y = torch.zeros(2, 3)
        net_mask = torch.tensor([[True, True, False], [True, True, True]])
        return pin_comp_idx, pin_offset_x, pin_offset_y, net_mask

    def test_output_is_scalar(self):
        ci, ox, oy, mask = self._make_simple()
        wl = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        pos = torch.tensor([[10000., 20000.], [50000., 20000.], [80000., 60000.]])
        loss = wl(pos)
        assert loss.dim() == 0  # scalar

    def test_gradient_exists(self):
        ci, ox, oy, mask = self._make_simple()
        wl = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        pos = torch.tensor([[10000., 20000.], [50000., 20000.], [80000., 60000.]],
                           requires_grad=True)
        loss = wl(pos)
        loss.backward()
        assert pos.grad is not None
        assert pos.grad.abs().sum() > 0

    def test_gradient_matches_finite_diff(self):
        ci, ox, oy, mask = self._make_simple()
        wl = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        pos = torch.tensor([[10000., 20000.], [50000., 20000.], [80000., 60000.]],
                           dtype=torch.float64, requires_grad=True)
        # Use double precision for numerical gradient check
        wl_d = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        assert torch.autograd.gradcheck(wl_d, (pos,), eps=1.0, atol=1e-3)

    def test_moving_apart_increases_loss(self):
        ci, ox, oy, mask = self._make_simple()
        wl = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        pos_close = torch.tensor([[20000., 20000.], [25000., 20000.], [30000., 25000.]])
        pos_far = torch.tensor([[10000., 10000.], [80000., 10000.], [50000., 80000.]])
        loss_close = wl(pos_close)
        loss_far = wl(pos_far)
        assert loss_far > loss_close

    def test_report(self):
        ci, ox, oy, mask = self._make_simple()
        wl = WirelengthLSE(ci, ox, oy, mask, gamma=0.001, board_dim_um=100000)
        pos = torch.tensor([[10000., 20000.], [50000., 20000.], [80000., 60000.]])
        wl(pos)
        r = wl.report()
        assert "value" in r
        assert "num_nets" in r
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_wl.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement wl.py**

```python
# placer/wl.py
"""Log-sum-exp HPWL — differentiable wirelength for analytical placement."""
import torch
import torch.nn as nn
from torch import Tensor


class WirelengthLSE(nn.Module):
    """Differentiable half-perimeter wirelength via log-sum-exp.

    For each net, computes:
        WL = (1/γ) * [logsumexp(γ·x) + logsumexp(-γ·x)
                     + logsumexp(γ·y) + logsumexp(-γ·y)]

    Pin positions = component_position + pad_offset.
    All coordinates in microns.
    """

    def __init__(
        self,
        pin_comp_idx: Tensor,
        pin_offset_x: Tensor,
        pin_offset_y: Tensor,
        net_mask: Tensor,
        gamma: float,
        board_dim_um: float,
    ):
        super().__init__()
        self.register_buffer("pin_comp_idx", pin_comp_idx)
        self.register_buffer("pin_offset_x", pin_offset_x)
        self.register_buffer("pin_offset_y", pin_offset_y)
        self.register_buffer("net_mask", net_mask)
        self.gamma = gamma
        self.board_dim_um = board_dim_um
        self.weight = 1.0
        self._last_value = 0.0

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total LSE-HPWL.

        Args:
            positions: (N, 2) tensor of component (x, y) in microns.

        Returns:
            Scalar loss.
        """
        # Gather pin positions: (num_nets, max_pins, 2)
        comp_pos = positions[self.pin_comp_idx]  # (num_nets, max_pins, 2)
        pin_x = comp_pos[:, :, 0] + self.pin_offset_x  # (num_nets, max_pins)
        pin_y = comp_pos[:, :, 1] + self.pin_offset_y

        # Mask invalid pins with large negative (for max) / large positive (for min)
        INF = 1e12
        pin_x_masked = pin_x.clone()
        pin_y_masked = pin_y.clone()
        pin_x_masked[~self.net_mask] = 0
        pin_y_masked[~self.net_mask] = 0

        g = self.gamma

        # logsumexp with masking: set masked entries to -inf for exp(γx) and +inf for exp(-γx)
        gx = g * pin_x
        gy = g * pin_y
        neg_gx = -g * pin_x
        neg_gy = -g * pin_y

        # Replace masked positions with -inf so they don't affect logsumexp
        mask_neginf = ~self.net_mask
        gx[mask_neginf] = -INF
        gy[mask_neginf] = -INF
        neg_gx[mask_neginf] = -INF
        neg_gy[mask_neginf] = -INF

        # LSE per net: (num_nets,)
        lse_x_max = torch.logsumexp(gx, dim=1)
        lse_x_min = torch.logsumexp(neg_gx, dim=1)
        lse_y_max = torch.logsumexp(gy, dim=1)
        lse_y_min = torch.logsumexp(neg_gy, dim=1)

        # HPWL per net ≈ (1/γ) * (lse_max + lse_min) for each axis
        wl_per_net = (1.0 / g) * (lse_x_max + lse_x_min + lse_y_max + lse_y_min)
        total = wl_per_net.sum()
        self._last_value = total.item()
        return total

    def report(self) -> dict:
        return {"value": self._last_value, "num_nets": self.pin_comp_idx.shape[0],
                "gamma": self.gamma}
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_wl.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/wl.py scripts/kicad/tests/test_wl.py
git commit -m "feat(placer): log-sum-exp HPWL PyTorch module"
```

---

### Task 4: Electric-Field Density Module

**Files:**
- Create: `scripts/kicad/placer/density_field.py`
- Create: `scripts/kicad/tests/test_density_field.py`

The density penalty using bell-shaped basis functions and 2D FFT Poisson solve (ePlace formulation).

- [ ] **Step 1: Write failing test**

```python
# tests/test_density_field.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.density_field import DensityField


class TestDensityField:
    def test_output_is_scalar(self):
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=torch.tensor([5000., 3000.]),
                          comp_heights_um=torch.tensor([5000., 2000.]))
        pos = torch.tensor([[30000., 40000.], [60000., 40000.]])
        loss = df(pos)
        assert loss.dim() == 0

    def test_gradient_exists(self):
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=torch.tensor([5000., 3000.]),
                          comp_heights_um=torch.tensor([5000., 2000.]))
        pos = torch.tensor([[30000., 40000.], [60000., 40000.]], requires_grad=True)
        loss = df(pos)
        loss.backward()
        assert pos.grad is not None and pos.grad.abs().sum() > 0

    def test_overlapping_increases_loss(self):
        ws = torch.tensor([10000., 10000.])
        hs = torch.tensor([10000., 10000.])
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=ws, comp_heights_um=hs)
        pos_apart = torch.tensor([[20000., 40000.], [70000., 40000.]])
        pos_overlap = torch.tensor([[40000., 40000.], [42000., 40000.]])
        loss_apart = df(pos_apart)
        loss_overlap = df(pos_overlap)
        assert loss_overlap > loss_apart

    def test_overflow_computation(self):
        ws = torch.tensor([10000., 10000.])
        hs = torch.tensor([10000., 10000.])
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=ws, comp_heights_um=hs)
        pos = torch.tensor([[40000., 40000.], [42000., 40000.]])
        df(pos)
        overflow = df.compute_overflow()
        assert overflow > 0  # overlapping → overflow

    def test_exclusion_zone(self):
        ws = torch.tensor([5000.])
        hs = torch.tensor([5000.])
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=ws, comp_heights_um=hs)
        # Set exclusion zone in bottom-right
        df.set_exclusion(x1_um=60000, y1_um=50000, x2_um=100000, y2_um=80000)
        # Component in exclusion zone should get very high loss
        pos_in = torch.tensor([[75000., 65000.]], requires_grad=True)
        pos_out = torch.tensor([[30000., 30000.]], requires_grad=True)
        loss_in = df(pos_in)
        loss_out = df(pos_out)
        assert loss_in > loss_out * 5  # much higher in exclusion

    def test_report(self):
        df = DensityField(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                          comp_widths_um=torch.tensor([5000.]),
                          comp_heights_um=torch.tensor([5000.]))
        df(torch.tensor([[50000., 40000.]]))
        r = df.report()
        assert "value" in r and "overflow" in r and "grid_shape" in r
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_density_field.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement density_field.py**

```python
# placer/density_field.py
"""Electric-field density penalty for analytical placement.

Uses bell-shaped basis functions to distribute component area across a
density grid, then solves the 2D Poisson equation via FFT to compute
smooth electrostatic potential. Components in high-density regions
receive gradients pushing them apart.

Reference: Lu et al., "ePlace: Electrostatics-Based Placement" (2015).
"""
import math
import torch
import torch.nn as nn
from torch import Tensor


class DensityField(nn.Module):
    """Differentiable density penalty via electrostatic potential.

    All coordinates in microns internally.
    """

    def __init__(
        self,
        board_w_um: float,
        board_h_um: float,
        bin_size_mm: float,
        comp_widths_um: Tensor,
        comp_heights_um: Tensor,
        target_density: float = 0.8,
    ):
        super().__init__()
        self.board_w = board_w_um
        self.board_h = board_h_um
        bin_size_um = bin_size_mm * 1000.0
        self.bin_w = bin_size_um
        self.num_bins_x = max(1, math.ceil(board_w_um / bin_size_um))
        self.num_bins_y = max(1, math.ceil(board_h_um / bin_size_um))
        self.register_buffer("comp_w", comp_widths_um)
        self.register_buffer("comp_h", comp_heights_um)
        self.target_density = target_density
        # Per-bin target density (can be modulated by RUDY)
        self.register_buffer("rho_target",
            torch.full((self.num_bins_y, self.num_bins_x), target_density))
        self.weight = 1.0
        self._last_value = 0.0
        self._last_overflow = 0.0
        self._density_map = None

    def set_exclusion(self, x1_um: float, y1_um: float, x2_um: float, y2_um: float):
        """Set ρ_target = 0 for bins overlapping the exclusion zone."""
        bx1 = max(0, int(x1_um / self.bin_w))
        by1 = max(0, int(y1_um / self.bin_w))
        bx2 = min(self.num_bins_x, math.ceil(x2_um / self.bin_w))
        by2 = min(self.num_bins_y, math.ceil(y2_um / self.bin_w))
        self.rho_target[by1:by2, bx1:bx2] = 0.0

    def modulate_target(self, congestion_map: Tensor):
        """Reduce ρ_target in congested bins (called by RUDY)."""
        # Where congestion > 1, reduce target density proportionally
        reduction = torch.clamp(congestion_map - 1.0, min=0.0) * 0.2
        self.rho_target = torch.clamp(self.target_density - reduction, min=0.0)

    def forward(self, positions: Tensor) -> Tensor:
        """Compute density penalty.

        Args:
            positions: (N, 2) tensor of component centers in microns.

        Returns:
            Scalar loss — sum of component_area × potential at component center.
        """
        N = positions.shape[0]
        device = positions.device

        # Build density map using bell-shaped basis functions
        density = torch.zeros(self.num_bins_y, self.num_bins_x, device=device)
        bin_centers_x = (torch.arange(self.num_bins_x, device=device) + 0.5) * self.bin_w
        bin_centers_y = (torch.arange(self.num_bins_y, device=device) + 0.5) * self.bin_w

        for i in range(N):
            cx, cy = positions[i, 0], positions[i, 1]
            w, h = self.comp_w[i], self.comp_h[i]

            # Bell-shaped basis function ψ(x) per axis
            dx = (bin_centers_x - cx).abs()
            psi_x = torch.where(
                dx <= w / 2,
                1.0 - 2.0 * dx ** 2 / w ** 2,
                torch.where(
                    dx <= w,
                    2.0 * (dx - w) ** 2 / w ** 2,
                    torch.zeros_like(dx)
                )
            )
            dy = (bin_centers_y - cy).abs()
            psi_y = torch.where(
                dy <= h / 2,
                1.0 - 2.0 * dy ** 2 / h ** 2,
                torch.where(
                    dy <= h,
                    2.0 * (dy - h) ** 2 / h ** 2,
                    torch.zeros_like(dy)
                )
            )
            # Outer product → density contribution
            density += psi_y.unsqueeze(1) * psi_x.unsqueeze(0)

        self._density_map = density.detach()

        # Excess density (above target)
        excess = torch.clamp(density - self.rho_target.to(device), min=0.0)

        # Solve Poisson equation via FFT: ∇²φ = -excess
        # Discrete: φ = ifft2(fft2(excess) / eigenvalues)
        ny, nx = excess.shape
        # Eigenvalues of discrete Laplacian
        wx = torch.arange(nx, device=device, dtype=torch.float32)
        wy = torch.arange(ny, device=device, dtype=torch.float32)
        wx = 2.0 * (1.0 - torch.cos(2.0 * math.pi * wx / nx))
        wy = 2.0 * (1.0 - torch.cos(2.0 * math.pi * wy / ny))
        eigenvalues = wy.unsqueeze(1) + wx.unsqueeze(0)
        eigenvalues[0, 0] = 1.0  # avoid division by zero (DC component)

        phi_fft = torch.fft.fft2(excess) / eigenvalues
        phi = torch.fft.ifft2(phi_fft).real

        # Loss = Σ qᵢ · φ(xᵢ, yᵢ) where qᵢ = component area
        total_loss = torch.tensor(0.0, device=device)
        for i in range(N):
            cx, cy = positions[i, 0], positions[i, 1]
            # Bilinear interpolation of potential at component center
            bx = cx / self.bin_w - 0.5
            by = cy / self.bin_w - 0.5
            bx = torch.clamp(bx, 0, nx - 2)
            by = torch.clamp(by, 0, ny - 2)
            ix = bx.long()
            iy = by.long()
            fx = bx - ix.float()
            fy = by - iy.float()
            phi_interp = (phi[iy, ix] * (1 - fx) * (1 - fy)
                        + phi[iy, ix + 1] * fx * (1 - fy)
                        + phi[iy + 1, ix] * (1 - fx) * fy
                        + phi[iy + 1, ix + 1] * fx * fy)
            area = self.comp_w[i] * self.comp_h[i]
            total_loss = total_loss + area * phi_interp

        self._last_value = total_loss.item()
        return total_loss

    def compute_overflow(self) -> float:
        """Compute placement density overflow ratio."""
        if self._density_map is None:
            return 0.0
        excess = torch.clamp(self._density_map - self.rho_target, min=0.0)
        total = self._density_map.sum()
        if total < 1e-9:
            return 0.0
        self._last_overflow = (excess.sum() / total).item()
        return self._last_overflow

    def report(self) -> dict:
        return {"value": self._last_value, "overflow": self._last_overflow,
                "grid_shape": (self.num_bins_y, self.num_bins_x)}
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_density_field.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/density_field.py scripts/kicad/tests/test_density_field.py
git commit -m "feat(placer): electric-field density penalty with FFT Poisson solve"
```

---

### Task 5: RUDY Congestion Estimator

**Files:**
- Create: `scripts/kicad/placer/congestion.py`
- Create: `scripts/kicad/tests/test_congestion.py`

Non-differentiable congestion estimator that modulates the density field's per-bin target.

- [ ] **Step 1: Write failing test**

```python
# tests/test_congestion.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.congestion import RUDYEstimator


class TestRUDY:
    def test_demand_map_shape(self):
        rudy = RUDYEstimator(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                             num_routing_layers=2, track_pitch_um=350)
        # 2 nets: bboxes in microns
        net_bboxes = torch.tensor([
            [10000, 10000, 50000, 40000],  # net 0
            [30000, 20000, 80000, 60000],  # net 1
        ], dtype=torch.float32)
        demand = rudy.compute_demand(net_bboxes)
        assert demand.shape == (rudy.num_bins_y, rudy.num_bins_x)
        assert demand.sum() > 0

    def test_congestion_ratio(self):
        rudy = RUDYEstimator(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                             num_routing_layers=2, track_pitch_um=350)
        net_bboxes = torch.tensor([
            [40000, 30000, 60000, 50000],  # small bbox → high demand density
        ] * 20, dtype=torch.float32)  # 20 nets in same area
        demand = rudy.compute_demand(net_bboxes)
        congestion = rudy.congestion_ratio(demand)
        # 20 nets in a small area should congest
        assert congestion.max() > 1.0

    def test_no_nets_no_congestion(self):
        rudy = RUDYEstimator(board_w_um=100000, board_h_um=80000, bin_size_mm=2.0,
                             num_routing_layers=2, track_pitch_um=350)
        net_bboxes = torch.zeros(0, 4)
        demand = rudy.compute_demand(net_bboxes)
        assert demand.sum() == 0
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_congestion.py -v`

- [ ] **Step 3: Implement congestion.py**

```python
# placer/congestion.py
"""RUDY congestion estimator — non-differentiable routing demand analysis.

Computes per-bin routing demand from net bounding boxes and compares
against available routing supply. Congested bins feed back into the
density penalty by reducing ρ_target, steering components away from
routing bottlenecks.
"""
import math
import torch
from torch import Tensor


class RUDYEstimator:
    """Rectangular Uniform wire DensitY estimator."""

    def __init__(
        self,
        board_w_um: float,
        board_h_um: float,
        bin_size_mm: float,
        num_routing_layers: int = 2,
        track_pitch_um: float = 350,  # track_width + clearance in µm
    ):
        bin_size_um = bin_size_mm * 1000.0
        self.bin_w = bin_size_um
        self.num_bins_x = max(1, math.ceil(board_w_um / bin_size_um))
        self.num_bins_y = max(1, math.ceil(board_h_um / bin_size_um))
        # Supply per bin: how many tracks fit (H + V directions)
        self.supply_per_bin = (bin_size_um * num_routing_layers * 2) / track_pitch_um

    def compute_demand(self, net_bboxes: Tensor) -> Tensor:
        """Compute routing demand per bin from net bounding boxes.

        Args:
            net_bboxes: (num_nets, 4) tensor of [x_min, y_min, x_max, y_max] in microns.

        Returns:
            (num_bins_y, num_bins_x) demand map.
        """
        device = net_bboxes.device if net_bboxes.numel() > 0 else torch.device("cpu")
        demand = torch.zeros(self.num_bins_y, self.num_bins_x, device=device)

        if net_bboxes.numel() == 0:
            return demand

        for i in range(net_bboxes.shape[0]):
            x1, y1, x2, y2 = net_bboxes[i]
            bbox_w = max((x2 - x1).item(), 1.0)
            bbox_h = max((y2 - y1).item(), 1.0)
            # Uniform demand across all bins in the bbox
            wire_density = 1.0 / (bbox_w * bbox_h)

            bx1 = max(0, int(x1.item() / self.bin_w))
            by1 = max(0, int(y1.item() / self.bin_w))
            bx2 = min(self.num_bins_x, math.ceil(x2.item() / self.bin_w))
            by2 = min(self.num_bins_y, math.ceil(y2.item() / self.bin_w))

            demand[by1:by2, bx1:bx2] += wire_density * self.bin_w * self.bin_w

        return demand

    def congestion_ratio(self, demand: Tensor) -> Tensor:
        """Compute demand/supply ratio per bin."""
        return demand / max(self.supply_per_bin, 1e-9)
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_congestion.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/congestion.py scripts/kicad/tests/test_congestion.py
git commit -m "feat(placer): RUDY congestion estimator for routing-aware density modulation"
```

---

### Task 6: BGA Escape Penalty Module

**Files:**
- Create: `scripts/kicad/placer/bga.py`
- Create: `scripts/kicad/tests/test_bga.py`

- [ ] **Step 1: Write failing test**

```python
# tests/test_bga.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.bga import BGAEscapePenalty


class TestBGAEscape:
    def test_no_penalty_outside_annulus(self):
        bga = BGAEscapePenalty(
            bga_centers_um=torch.tensor([[50000., 40000.]]),
            bga_radii_um=torch.tensor([5000.]),
            escape_radii_um=torch.tensor([10000.]),
            bga_comp_indices=torch.tensor([0]),
        )
        # comp1 far from BGA
        pos = torch.tensor([[50000., 40000.], [80000., 40000.]])
        loss = bga(pos)
        assert loss.item() < 1e-6  # no penalty

    def test_penalty_inside_annulus(self):
        bga = BGAEscapePenalty(
            bga_centers_um=torch.tensor([[50000., 40000.]]),
            bga_radii_um=torch.tensor([5000.]),
            escape_radii_um=torch.tensor([10000.]),
            bga_comp_indices=torch.tensor([0]),
        )
        # comp1 inside escape annulus
        pos = torch.tensor([[50000., 40000.], [55000., 40000.]])
        loss = bga(pos)
        assert loss.item() > 0

    def test_gradient_pushes_outward(self):
        bga = BGAEscapePenalty(
            bga_centers_um=torch.tensor([[50000., 40000.]]),
            bga_radii_um=torch.tensor([5000.]),
            escape_radii_um=torch.tensor([10000.]),
            bga_comp_indices=torch.tensor([0]),
        )
        pos = torch.tensor([[50000., 40000.], [55000., 40000.]], requires_grad=True)
        loss = bga(pos)
        loss.backward()
        # Gradient on comp1 should push it away from BGA center (positive x direction)
        assert pos.grad[1, 0] > 0  # pushed right (away from center)
```

- [ ] **Step 2: Run test to verify it fails**

- [ ] **Step 3: Implement bga.py**

```python
# placer/bga.py
"""BGA escape penalty — keeps components out of BGA fanout zone."""
import torch
import torch.nn as nn
from torch import Tensor


class BGAEscapePenalty(nn.Module):
    """Annular keep-out around BGA components.

    Penalizes any movable component within the escape annulus
    (from BGA edge to BGA edge + escape radius).
    """

    def __init__(
        self,
        bga_centers_um: Tensor,
        bga_radii_um: Tensor,
        escape_radii_um: Tensor,
        bga_comp_indices: Tensor,
    ):
        super().__init__()
        self.register_buffer("bga_centers", bga_centers_um)
        self.register_buffer("bga_radii", bga_radii_um)
        self.register_buffer("escape_radii", escape_radii_um)
        self.register_buffer("bga_comp_idx", bga_comp_indices)
        self.weight = 1.0
        self._last_value = 0.0

    def forward(self, positions: Tensor) -> Tensor:
        N = positions.shape[0]
        total = torch.tensor(0.0, device=positions.device)

        for b in range(self.bga_centers.shape[0]):
            center = self.bga_centers[b]
            r_escape = self.escape_radii[b]
            bga_idx = self.bga_comp_idx[b]

            for i in range(N):
                if i == bga_idx:
                    continue
                dist = torch.norm(positions[i] - center)
                penalty = torch.clamp(r_escape - dist, min=0.0) ** 2
                total = total + penalty

        self._last_value = total.item()
        return total

    def report(self) -> dict:
        return {"value": self._last_value, "num_bgas": self.bga_centers.shape[0]}
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_bga.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/bga.py scripts/kicad/tests/test_bga.py
git commit -m "feat(placer): BGA escape penalty — annular keep-out"
```

---

### Task 7: Near-Constraint Penalty Module

**Files:**
- Create: `scripts/kicad/placer/near_penalty.py`
- Create: `scripts/kicad/tests/test_near_penalty.py`

- [ ] **Step 1: Write failing test**

```python
# tests/test_near_penalty.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.near_penalty import NearConstraintPenalty


class TestNearPenalty:
    def test_no_penalty_within_distance(self):
        nc = NearConstraintPenalty(
            pairs=torch.tensor([[0, 1]]),
            max_distances_um=torch.tensor([10000.]),
        )
        pos = torch.tensor([[10000., 20000.], [15000., 20000.]])
        loss = nc(pos)
        assert loss.item() < 1e-6

    def test_penalty_exceeds_distance(self):
        nc = NearConstraintPenalty(
            pairs=torch.tensor([[0, 1]]),
            max_distances_um=torch.tensor([10000.]),
        )
        pos = torch.tensor([[10000., 20000.], [50000., 20000.]])
        loss = nc(pos)
        assert loss.item() > 0

    def test_gradient_pulls_together(self):
        nc = NearConstraintPenalty(
            pairs=torch.tensor([[0, 1]]),
            max_distances_um=torch.tensor([10000.]),
        )
        pos = torch.tensor([[10000., 20000.], [50000., 20000.]], requires_grad=True)
        loss = nc(pos)
        loss.backward()
        # comp0 should be pulled right, comp1 pulled left
        assert pos.grad[0, 0] < 0  # comp0 pulled toward comp1 (negative... wait)
        # Actually: d(loss)/d(pos[0,x]) should push comp0 toward comp1
        # dist = |50000 - 10000| = 40000, penalty = (40000 - 10000)^2
        # d/dx0 = 2*(dist-max_d) * d(dist)/d(x0) = 2*30000 * (-1) < 0
        # So grad on comp0 x is negative → comp0 moves right (toward comp1? no...)
        # Wait: x0=10000, x1=50000, dist = x1-x0 = 40000
        # d(dist)/d(x0) = -1, so d(loss)/d(x0) = 2*(40000-10000)*(-1) = -60000
        # gradient is -60000 → optimizer does pos -= lr*grad → pos += 60000*lr → moves right ✓
```

- [ ] **Step 2: Run test to verify it fails**

- [ ] **Step 3: Implement near_penalty.py**

```python
# placer/near_penalty.py
"""Near-constraint penalty — soft distance constraint for analytical placement."""
import torch
import torch.nn as nn
from torch import Tensor


class NearConstraintPenalty(nn.Module):
    """Quadratic penalty when component pairs exceed max distance."""

    def __init__(self, pairs: Tensor, max_distances_um: Tensor):
        """
        Args:
            pairs: (K, 2) int64 — component index pairs (ref_A, target_B)
            max_distances_um: (K,) float32 — max allowed distance per pair in microns
        """
        super().__init__()
        self.register_buffer("pairs", pairs)
        self.register_buffer("max_dist", max_distances_um)
        self.weight = 1.0
        self._last_value = 0.0

    def forward(self, positions: Tensor) -> Tensor:
        if self.pairs.shape[0] == 0:
            return torch.tensor(0.0, device=positions.device)
        pos_a = positions[self.pairs[:, 0]]  # (K, 2)
        pos_b = positions[self.pairs[:, 1]]  # (K, 2)
        dist = torch.norm(pos_a - pos_b, dim=1)  # (K,)
        excess = torch.clamp(dist - self.max_dist, min=0.0)
        total = (excess ** 2).sum()
        self._last_value = total.item()
        return total

    def report(self) -> dict:
        return {"value": self._last_value, "num_pairs": self.pairs.shape[0]}
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_near_penalty.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/near_penalty.py scripts/kicad/tests/test_near_penalty.py
git commit -m "feat(placer): near-constraint soft penalty for analytical placement"
```

---

### Task 8: Analytical Placement Engine

**Files:**
- Create: `scripts/kicad/placer/analytical.py`
- Create: `scripts/kicad/tests/test_analytical.py`

The top-level engine that owns the Nesterov optimization loop, γ scheduling, w_dn overflow feedback, RUDY integration, rotation search, and warm-start/cold-start comparison.

- [ ] **Step 1: Write failing integration test**

```python
# tests/test_analytical.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import torch
from placer.analytical import AnalyticalPlacer
from placer.netlist import Netlist, NetInfo


class TestAnalyticalPlacer:
    def _make_simple(self):
        """5-component test case with 3 signal nets."""
        nl = Netlist()
        nl.nets["N1"] = NetInfo(name="N1", pads=[("A", 0, 0), ("B", 20000, 0)])
        nl.nets["N2"] = NetInfo(name="N2", pads=[("B", 20000, 0), ("C", 40000, 0)])
        nl.nets["N3"] = NetInfo(name="N3", pads=[("C", 40000, 0), ("D", 60000, 20000)])
        nl.ref_nets = {"A": {"N1"}, "B": {"N1", "N2"}, "C": {"N2", "N3"},
                       "D": {"N3"}, "E": set()}
        nl.ref_positions = {"A": (0,0), "B": (20000,0), "C": (40000,0),
                            "D": (60000,20000), "E": (80000,40000)}
        return nl

    def test_produces_positions(self):
        nl = self._make_simple()
        placer = AnalyticalPlacer(
            board_w_mm=100, board_h_mm=80,
            comp_refs=["A", "B", "C", "D", "E"],
            comp_widths_mm=[5, 3, 5, 3, 2],
            comp_heights_mm=[5, 2, 5, 2, 1],
            fixed_mask=[False]*5,
            netlist=nl,
            near_pairs=[], near_max_dists=[],
            bga_indices=[], bga_radii_mm=[], bga_escape_mm=[],
            exclusions=[],
            max_iterations=100,
            device=torch.device("cpu"),
        )
        positions = placer.place()
        assert positions.shape == (5, 2)

    def test_positions_within_board(self):
        nl = self._make_simple()
        placer = AnalyticalPlacer(
            board_w_mm=100, board_h_mm=80,
            comp_refs=["A", "B", "C", "D", "E"],
            comp_widths_mm=[5, 3, 5, 3, 2],
            comp_heights_mm=[5, 2, 5, 2, 1],
            fixed_mask=[False]*5,
            netlist=nl,
            near_pairs=[], near_max_dists=[],
            bga_indices=[], bga_radii_mm=[], bga_escape_mm=[],
            exclusions=[],
            max_iterations=100,
            device=torch.device("cpu"),
        )
        positions = placer.place()  # returns mm
        assert (positions[:, 0] >= 0).all() and (positions[:, 0] <= 100).all()
        assert (positions[:, 1] >= 0).all() and (positions[:, 1] <= 80).all()

    def test_connected_components_placed_closer(self):
        nl = self._make_simple()
        placer = AnalyticalPlacer(
            board_w_mm=100, board_h_mm=80,
            comp_refs=["A", "B", "C", "D", "E"],
            comp_widths_mm=[5, 3, 5, 3, 2],
            comp_heights_mm=[5, 2, 5, 2, 1],
            fixed_mask=[False]*5,
            netlist=nl,
            near_pairs=[], near_max_dists=[],
            bga_indices=[], bga_radii_mm=[], bga_escape_mm=[],
            exclusions=[],
            max_iterations=500,
            device=torch.device("cpu"),
        )
        positions = placer.place()
        # A↔B should be closer than A↔E (E has no connection to A)
        dist_ab = torch.norm(positions[0] - positions[1])
        dist_ae = torch.norm(positions[0] - positions[4])
        assert dist_ab < dist_ae

    def test_fixed_components_dont_move(self):
        nl = self._make_simple()
        placer = AnalyticalPlacer(
            board_w_mm=100, board_h_mm=80,
            comp_refs=["A", "B", "C", "D", "E"],
            comp_widths_mm=[5, 3, 5, 3, 2],
            comp_heights_mm=[5, 2, 5, 2, 1],
            fixed_mask=[True, False, False, False, False],
            netlist=nl,
            near_pairs=[], near_max_dists=[],
            bga_indices=[], bga_radii_mm=[], bga_escape_mm=[],
            exclusions=[],
            max_iterations=200,
            device=torch.device("cpu"),
        )
        # Set A's initial position
        placer.initial_positions_mm = torch.tensor(
            [[10., 20.], [50., 40.], [50., 40.], [50., 40.], [50., 40.]])
        positions = placer.place()
        # A should stay at (10, 20)
        assert abs(positions[0, 0].item() - 10.0) < 0.1
        assert abs(positions[0, 1].item() - 20.0) < 0.1

    def test_objective_decreases(self):
        nl = self._make_simple()
        placer = AnalyticalPlacer(
            board_w_mm=100, board_h_mm=80,
            comp_refs=["A", "B", "C", "D", "E"],
            comp_widths_mm=[5, 3, 5, 3, 2],
            comp_heights_mm=[5, 2, 5, 2, 1],
            fixed_mask=[False]*5,
            netlist=nl,
            near_pairs=[], near_max_dists=[],
            bga_indices=[], bga_radii_mm=[], bga_escape_mm=[],
            exclusions=[],
            max_iterations=200,
            device=torch.device("cpu"),
        )
        positions = placer.place()
        # Check that recorded losses show improvement
        assert len(placer.loss_history) > 10
        assert placer.loss_history[-1] < placer.loss_history[0]
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_analytical.py -v`

- [ ] **Step 3: Implement analytical.py**

```python
# placer/analytical.py
"""Analytical placement engine — DREAMPlace-style Nesterov gradient descent.

Optimizes all movable component positions simultaneously by minimizing:
  L = w_wl*WL + w_dn*DN + w_bg*BG + w_nr*NR

Where WL = log-sum-exp HPWL, DN = electric-field density (with RUDY
congestion modulation), BG = BGA escape penalty, NR = near-constraint
penalty. All terms are differentiable PyTorch modules.

Internal units: microns (mm × 1000) for γ scaling parity with DREAMPlace.
"""
import torch
from torch import Tensor
from typing import Optional

from placer.wl import WirelengthLSE
from placer.density_field import DensityField
from placer.congestion import RUDYEstimator
from placer.bga import BGAEscapePenalty
from placer.near_penalty import NearConstraintPenalty
from placer.netlist import Netlist


class AnalyticalPlacer:
    """Top-level analytical placement engine."""

    def __init__(
        self,
        board_w_mm: float,
        board_h_mm: float,
        comp_refs: list[str],
        comp_widths_mm: list[float],
        comp_heights_mm: list[float],
        fixed_mask: list[bool],
        netlist: Netlist,
        near_pairs: list[tuple[int, int]],
        near_max_dists: list[float],
        bga_indices: list[int],
        bga_radii_mm: list[float],
        bga_escape_mm: list[float],
        exclusions: list[tuple[float, float, float, float]],
        max_iterations: int = 3000,
        gamma_step: int = 200,
        target_overflow: float = 0.10,
        density_bin_size: float = 1.0,
        rudy_interval: int = 50,
        w_wl: float = 1.0,
        w_dn: float = 0.01,
        w_bg: float = 0.5,
        w_nr: float = 1.0,
        lr: float = 0.01,
        momentum: float = 0.9,
        device: Optional[torch.device] = None,
    ):
        self.device = device or torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.N = len(comp_refs)
        self.comp_refs = comp_refs
        self.max_iterations = max_iterations
        self.gamma_step = gamma_step
        self.target_overflow = target_overflow
        self.rudy_interval = rudy_interval
        self.w_wl = w_wl
        self.w_dn_initial = w_dn
        self.w_bg = w_bg
        self.w_nr = w_nr
        self.lr = lr
        self.momentum = momentum

        # Convert to microns
        self.board_w_um = board_w_mm * 1000.0
        self.board_h_um = board_h_mm * 1000.0
        self.comp_w_um = torch.tensor([w * 1000.0 for w in comp_widths_mm],
                                       dtype=torch.float32, device=self.device)
        self.comp_h_um = torch.tensor([h * 1000.0 for h in comp_heights_mm],
                                       dtype=torch.float32, device=self.device)
        self.fixed = torch.tensor(fixed_mask, dtype=torch.bool, device=self.device)

        # Initial positions: center of board (cold start)
        self.initial_positions_mm = torch.full((self.N, 2),
            fill_value=0.0, dtype=torch.float32)
        self.initial_positions_mm[:, 0] = board_w_mm / 2
        self.initial_positions_mm[:, 1] = board_h_mm / 2

        # Build terms
        net_tensors = netlist.build_tensors(comp_refs, device=self.device)
        gamma0 = 1.0 / max(self.board_w_um, self.board_h_um)

        self.wl_term = WirelengthLSE(
            net_tensors["pin_comp_idx"], net_tensors["pin_offset_x"],
            net_tensors["pin_offset_y"], net_tensors["net_mask"],
            gamma=gamma0, board_dim_um=max(self.board_w_um, self.board_h_um),
        ).to(self.device)

        self.density_term = DensityField(
            self.board_w_um, self.board_h_um, density_bin_size,
            self.comp_w_um, self.comp_h_um,
        ).to(self.device)

        for ex in exclusions:
            self.density_term.set_exclusion(
                ex[0]*1000, ex[1]*1000, ex[2]*1000, ex[3]*1000)

        self.rudy = RUDYEstimator(
            self.board_w_um, self.board_h_um, density_bin_size,
            num_routing_layers=2,
            track_pitch_um=350,
        )

        if bga_indices:
            bga_centers = self.initial_positions_mm[bga_indices] * 1000.0
            self.bga_term = BGAEscapePenalty(
                bga_centers.to(self.device),
                torch.tensor([r*1000 for r in bga_radii_mm], device=self.device),
                torch.tensor([e*1000 for e in bga_escape_mm], device=self.device),
                torch.tensor(bga_indices, device=self.device),
            ).to(self.device)
        else:
            self.bga_term = None

        if near_pairs:
            self.near_term = NearConstraintPenalty(
                torch.tensor(near_pairs, dtype=torch.long, device=self.device),
                torch.tensor([d*1000 for d in near_max_dists],
                             dtype=torch.float32, device=self.device),
            ).to(self.device)
        else:
            self.near_term = None

        self.loss_history: list[float] = []
        self.diagnostics: list[dict] = []

    def place(self) -> Tensor:
        """Run analytical placement. Returns (N, 2) positions in mm."""
        # Initialize positions in microns
        pos = (self.initial_positions_mm.clone().to(self.device) * 1000.0)
        pos.requires_grad_(True)
        velocity = torch.zeros_like(pos)

        w_dn = self.w_dn_initial
        gamma = self.wl_term.gamma
        beta = self.momentum

        for it in range(self.max_iterations):
            # Nesterov lookahead
            y = pos + beta * velocity

            # Compute loss
            loss_wl = self.w_wl * self.wl_term(y)
            loss_dn = w_dn * self.density_term(y)
            loss_bg = self.w_bg * self.bga_term(y) if self.bga_term else 0.0
            loss_nr = self.w_nr * self.near_term(y) if self.near_term else 0.0
            loss = loss_wl + loss_dn + loss_bg + loss_nr

            # Backward
            if pos.grad is not None:
                pos.grad.zero_()
            loss.backward()
            grads = pos.grad.clone()

            # Zero gradients for fixed components
            grads[self.fixed] = 0.0

            # Projected GD: zero outward-pointing gradients for clamped components
            at_left = pos.data[:, 0] <= 0
            at_right = pos.data[:, 0] >= self.board_w_um
            at_top = pos.data[:, 1] <= 0
            at_bottom = pos.data[:, 1] >= self.board_h_um
            grads[at_left & (grads[:, 0] < 0), 0] = 0
            grads[at_right & (grads[:, 0] > 0), 0] = 0
            grads[at_top & (grads[:, 1] < 0), 1] = 0
            grads[at_bottom & (grads[:, 1] > 0), 1] = 0

            # Nesterov update
            velocity = beta * velocity - self.lr * grads
            with torch.no_grad():
                pos.data += velocity
                # Clamp to board bounds
                pos.data[:, 0].clamp_(0, self.board_w_um)
                pos.data[:, 1].clamp_(0, self.board_h_um)
                # Restore fixed positions
                fixed_pos = self.initial_positions_mm.to(self.device) * 1000.0
                pos.data[self.fixed] = fixed_pos[self.fixed]

            self.loss_history.append(loss.item())

            # Diagnostics every 50 iterations
            if it % 50 == 0:
                diag = {"iter": it, "loss": loss.item(),
                        "wl": self.wl_term.report()["value"],
                        "dn": self.density_term.report()["value"],
                        "overflow": self.density_term.compute_overflow()}
                self.diagnostics.append(diag)

                # RUDY congestion update
                if it > 0 and it % self.rudy_interval == 0:
                    with torch.no_grad():
                        # Compute net bounding boxes from current positions
                        net_tensors_pos = pos.data[self.wl_term.pin_comp_idx]
                        pin_x = net_tensors_pos[:, :, 0] + self.wl_term.pin_offset_x
                        pin_y = net_tensors_pos[:, :, 1] + self.wl_term.pin_offset_y
                        mask = self.wl_term.net_mask
                        INF = 1e12
                        pin_x_for_min = pin_x.clone(); pin_x_for_min[~mask] = INF
                        pin_x_for_max = pin_x.clone(); pin_x_for_max[~mask] = -INF
                        pin_y_for_min = pin_y.clone(); pin_y_for_min[~mask] = INF
                        pin_y_for_max = pin_y.clone(); pin_y_for_max[~mask] = -INF
                        bboxes = torch.stack([
                            pin_x_for_min.min(dim=1).values,
                            pin_y_for_min.min(dim=1).values,
                            pin_x_for_max.max(dim=1).values,
                            pin_y_for_max.max(dim=1).values,
                        ], dim=1)
                        demand = self.rudy.compute_demand(bboxes)
                        congestion = self.rudy.congestion_ratio(demand)
                        self.density_term.modulate_target(congestion)

            # γ schedule
            if it > 0 and it % self.gamma_step == 0:
                gamma *= 2.0
                self.wl_term.gamma = gamma

            # w_dn overflow feedback
            overflow = self.density_term.compute_overflow()
            if overflow > self.target_overflow:
                w_dn *= 1.1
            elif overflow < 0.5 * self.target_overflow:
                w_dn *= 0.95

        # Return positions in mm
        return (pos.detach() / 1000.0).cpu()
```

- [ ] **Step 4: Run tests**

Run: `cd scripts/kicad && uv run --with torch pytest tests/test_analytical.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/analytical.py scripts/kicad/tests/test_analytical.py
git commit -m "feat(placer): analytical placement engine — Nesterov GD with all terms"
```

---

### Task 9: Integrate into layout_board.py

**Files:**
- Modify: `scripts/kicad/layout_board.py`

Replace Phase 2 (group placement) with a call to `AnalyticalPlacer.place()`. Keep Phase 1 (anchors), Phase 3 (legalization), and all later phases.

- [ ] **Step 1: Build the integration bridge**

In `layout_board.py`, add a new function `phase_2_analytical()` that:

1. Builds the component list (refs, sizes, fixed_mask) from the fp_lookup and constraints
2. Extracts netlist from the board
3. Maps near-constraints to index pairs
4. Identifies BGAs (pad count > 16)
5. Collects exclusion zones
6. Calls `AnalyticalPlacer.place()`
7. Writes positions back to KiCad via `place_footprint()`
8. Registers in PlacementState

The function should accept `warm_start=True` to initialize from current KiCad positions, and also run a cold-start, picking the better result.

- [ ] **Step 2: Replace Phase 2 call in main()**

Change the group placement loop to call `phase_2_analytical()` instead. Keep the fallback: if PyTorch is not available (`ImportError`), fall back to V3 group placement.

- [ ] **Step 3: Test with KiCad running**

Run: `cd scripts/kicad && uv run --with torch layout_board.py`
Expected: Placement completes, verification passes (zero overlaps after legalization)

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/layout_board.py
git commit -m "feat(placer): integrate analytical placement into layout_board.py Phase 2"
```

---

### Task 10: End-to-End Validation

**Files:** No new files. Manual verification + automated routing test.

- [ ] **Step 1: Run full pipeline**

```bash
cd scripts/kicad
uv run --with torch layout_board.py  # place
# save board
python3 -c "from kipy import KiCad; KiCad().get_board().save()"
# route
cd ../../.tools/KiCadRoutingTools
uv run --with numpy --with scipy --with shapely python route.py \
  ../../hardware/kvm-carrier.kicad_pcb \
  ../../hardware/kvm-carrier-routed.kicad_pcb \
  --auto --layers F.Cu B.Cu --track-width 0.2 --clearance 0.15 \
  --via-size 0.45 --via-drill 0.2 --via-cost 20 \
  --max-iterations 500000 --max-ripup 5 --grid-step 0.05
```

Expected: Route completion ≥ 80% (up from 56%)

- [ ] **Step 2: Render and verify**

```bash
cd ../..
mise run kicad:render  # generates PNGs + GLB
```

Verify: zero overlaps, all constraints satisfied, routing channels visible around BGA.

- [ ] **Step 3: Compare cold-start vs warm-start**

Check the diagnostic logs from the analytical placer. Record which initialization produced the better objective and route completion.

- [ ] **Step 4: Commit final state**

```bash
git add hardware/kvm-carrier.kicad_pcb hardware/kvm-carrier-routed.kicad_pcb
git commit -m "feat(placer): V4 analytical placement — validated, routing ≥80%"
```

---

## Self-Review

**Spec coverage:**
- ✅ Nesterov GD with lookahead gradient (Task 8, `analytical.py`)
- ✅ LSE-HPWL with γ schedule (Task 3, `wl.py`)
- ✅ Electric-field density with FFT Poisson (Task 4, `density_field.py`)
- ✅ Overflow feedback with bidirectional w_dn (Task 8, `analytical.py`)
- ✅ RUDY congestion modulating density target (Task 5 + Task 8)
- ✅ BGA escape annular penalty (Task 6, `bga.py`)
- ✅ Near-constraint soft penalty (Task 7, `near_penalty.py`)
- ✅ Exclusion zones via ρ_target = 0 (Task 4, `density_field.py::set_exclusion`)
- ✅ Projected gradient descent (Task 8, `analytical.py`)
- ✅ Rotation search — NOT in this plan (spec says outer loop over rotations, but the initial plan focuses on getting placement working with default rotations; rotation search is a follow-up optimization)
- ✅ Warm-start vs cold-start (Task 9)
- ✅ Internal units in microns (all modules use µm, conversion in analytical.py)
- ✅ PlacementTerm protocol with `report()` (all modules)
- ✅ GPU/CPU via device parameter (Task 8)
- ✅ Board config extensions (Task 1)

**Gap:** Rotation search is mentioned in the spec but not implemented in this plan. It can be added as a follow-up task after the core analytical placer is working and validated.

**Placeholder scan:** No TBDs, TODOs, or "implement later" found.

**Type consistency:** `WirelengthLSE`, `DensityField`, `BGAEscapePenalty`, `NearConstraintPenalty` all use `forward(positions: Tensor) -> Tensor` and `report() -> dict` consistently. `AnalyticalPlacer.place() -> Tensor` returns mm. `build_tensors()` returns dict with consistent key names across tests and implementation.

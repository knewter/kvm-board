"""Analytical placement engine — Nesterov gradient descent with all terms.

Combines WirelengthLSE, DensityFieldPenalty, BGAEscapePenalty, and
NearConstraintPenalty into a single optimisation loop using Nesterov
momentum (lookahead) gradient descent.

Features:
- Fixed-component masking (zero gradients for fixed refs)
- Projected GD: zero outward-pointing gradients at board edges
- Clamp to board bounds after each step
- Adaptive gamma schedule (doubles every gamma_step iterations)
- Density weight overflow feedback (w_dn adapts to actual overflow)
- RUDY congestion update at regular intervals
- Diagnostic logging every 50 iterations

All internal computation is in **microns** (mm x 1000).  Input and output
positions are in **mm**.
"""
from __future__ import annotations

import logging
from typing import Optional

import torch
import torch.nn as nn
from torch import Tensor

from placer.wl import WirelengthLSE
from placer.density_field import DensityFieldPenalty
from placer.congestion import RUDYEstimator
from placer.bga import BGAEscapePenalty
from placer.near_penalty import NearConstraintPenalty
from placer.netlist import Netlist

logger = logging.getLogger(__name__)

MM_TO_UM = 1_000.0


class AnalyticalPlacer:
    """Nesterov-accelerated analytical placement engine.

    Builds all placement penalty terms and runs gradient descent to find
    component positions that minimise a weighted combination of wirelength,
    density, BGA escape, and near-constraint penalties.

    Parameters
    ----------
    board_w_mm, board_h_mm : float
        Board dimensions in mm.
    comp_refs : list[str]
        Component reference designators, one per component.
    comp_widths_mm, comp_heights_mm : list[float]
        Component dimensions in mm.
    fixed_mask : list[bool]
        True for components whose position must not change.
    netlist : Netlist
        Connectivity information.
    near_pairs : list[tuple[int, int]]
        Index pairs for near-constraints.
    near_max_dists : list[float]
        Maximum allowed distance (mm) for each near-pair.
    bga_indices : list[int]
        Component indices that are BGAs.
    bga_radii_mm : list[float]
        Physical radius of each BGA (mm).
    bga_escape_mm : list[float]
        Escape-zone radius for each BGA (mm).
    exclusions : list[tuple[float, float, float, float]]
        Keep-out rectangles (x1, y1, x2, y2) in mm.
    max_iterations : int
        Maximum number of gradient descent steps.
    gamma_step : int
        Double gamma every this many iterations.
    target_overflow : float
        Target density overflow ratio.
    density_bin_size : float
        Density grid bin size in mm.
    rudy_interval : int
        Recompute RUDY congestion every this many iterations.
    w_wl, w_dn, w_bg, w_nr : float
        Weights for wirelength, density, BGA, and near-constraint terms.
    lr : float
        Learning rate.
    momentum : float
        Nesterov momentum coefficient (beta).
    device : torch.device or None
        Compute device; defaults to CPU.
    """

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
    ) -> None:
        self.device = device or torch.device("cpu")
        self.board_w_mm = board_w_mm
        self.board_h_mm = board_h_mm
        self.board_w_um = board_w_mm * MM_TO_UM
        self.board_h_um = board_h_mm * MM_TO_UM
        self.comp_refs = list(comp_refs)
        self.num_comps = len(comp_refs)
        self.max_iterations = max_iterations
        self.gamma_step = gamma_step
        self.target_overflow = target_overflow
        self.rudy_interval = rudy_interval
        self.lr = lr
        self.momentum = momentum

        # Weights (w_dn is mutable — adjusted by overflow feedback)
        self.w_wl = w_wl
        self.w_dn = w_dn
        self.w_bg = w_bg
        self.w_nr = w_nr

        # Component geometry in microns
        self._comp_widths_um = torch.tensor(
            [w * MM_TO_UM for w in comp_widths_mm], dtype=torch.float32, device=self.device
        )
        self._comp_heights_um = torch.tensor(
            [h * MM_TO_UM for h in comp_heights_mm], dtype=torch.float32, device=self.device
        )

        # Fixed mask
        self._fixed_mask = torch.tensor(fixed_mask, dtype=torch.bool, device=self.device)

        # Default initial positions: board centre with small jitter so
        # components are distinguishable from the start.
        self.initial_positions_mm = torch.empty(
            (self.num_comps, 2),
            dtype=torch.float32,
            device=self.device,
        )
        self.initial_positions_mm[:, 0] = board_w_mm / 2.0
        self.initial_positions_mm[:, 1] = board_h_mm / 2.0
        # Deterministic spread: evenly space along a small range around centre
        if self.num_comps > 1:
            spread_x = min(board_w_mm * 0.3, 20.0)
            spread_y = min(board_h_mm * 0.3, 20.0)
            offsets = torch.linspace(-0.5, 0.5, self.num_comps, device=self.device)
            self.initial_positions_mm[:, 0] += offsets * spread_x
            self.initial_positions_mm[:, 1] += offsets * spread_y

        # ---- Build placement terms ----

        # 1. Wirelength (LSE)
        self._netlist = netlist
        tensors = netlist.build_tensors(comp_refs, device=self.device)
        initial_gamma = 0.001  # will be doubled on schedule; small for smooth start
        self._wl_term = WirelengthLSE(
            pin_comp_idx=tensors["pin_comp_idx"],
            pin_offset_x=tensors["pin_offset_x"] * MM_TO_UM,  # convert mm offsets to um
            pin_offset_y=tensors["pin_offset_y"] * MM_TO_UM,
            net_mask=tensors["net_mask"],
            gamma=initial_gamma,
            board_dim_um=(self.board_w_um, self.board_h_um),
        ).to(self.device)

        # 2. Density field penalty
        self._density_term = DensityFieldPenalty(
            board_w_um=self.board_w_um,
            board_h_um=self.board_h_um,
            comp_widths_um=self._comp_widths_um,
            comp_heights_um=self._comp_heights_um,
            bin_size_mm=density_bin_size,
        ).to(self.device)

        # Apply exclusion zones
        for x1, y1, x2, y2 in exclusions:
            self._density_term.set_exclusion(
                x1 * MM_TO_UM, y1 * MM_TO_UM,
                x2 * MM_TO_UM, y2 * MM_TO_UM,
            )

        # 3. BGA escape penalty
        if bga_indices:
            # BGA centres come from initial positions (they should be fixed)
            bga_centers = self.initial_positions_mm[bga_indices] * MM_TO_UM
            self._bga_term: Optional[BGAEscapePenalty] = BGAEscapePenalty(
                bga_centers_um=bga_centers,
                bga_radii_um=torch.tensor(
                    [r * MM_TO_UM for r in bga_radii_mm], dtype=torch.float32, device=self.device
                ),
                escape_radii_um=torch.tensor(
                    [e * MM_TO_UM for e in bga_escape_mm], dtype=torch.float32, device=self.device
                ),
                bga_comp_indices=torch.tensor(bga_indices, dtype=torch.int64, device=self.device),
            ).to(self.device)
        else:
            self._bga_term = None

        # 4. Near-constraint penalty
        if near_pairs:
            pairs_t = torch.tensor(near_pairs, dtype=torch.int64, device=self.device)
            max_dists_t = torch.tensor(
                [d * MM_TO_UM for d in near_max_dists], dtype=torch.float32, device=self.device
            )
        else:
            pairs_t = torch.zeros((0, 2), dtype=torch.int64, device=self.device)
            max_dists_t = torch.zeros((0,), dtype=torch.float32, device=self.device)

        self._near_term = NearConstraintPenalty(
            pairs=pairs_t,
            max_distances_um=max_dists_t,
        ).to(self.device)

        # 5. RUDY congestion estimator (non-differentiable, used to modulate density)
        self._rudy = RUDYEstimator(
            board_w_um=self.board_w_um,
            board_h_um=self.board_h_um,
            bin_size_mm=density_bin_size,
        )

        # Net tensor info for RUDY bbox computation
        self._net_tensors = tensors

        # Output storage
        self.loss_history: list[float] = []
        self.diagnostics: list[dict] = []

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _compute_net_bboxes(self, positions_um: Tensor) -> Tensor:
        """Compute per-net bounding boxes from current positions (um).

        Returns (num_nets, 4) tensor [x_min, y_min, x_max, y_max] or empty.
        """
        pin_comp_idx = self._net_tensors["pin_comp_idx"]  # (N_nets, max_pins)
        net_mask = self._net_tensors["net_mask"]           # (N_nets, max_pins)

        if pin_comp_idx.numel() == 0:
            return torch.zeros((0, 4), dtype=torch.float32, device=self.device)

        pin_offset_x = self._net_tensors["pin_offset_x"] * MM_TO_UM
        pin_offset_y = self._net_tensors["pin_offset_y"] * MM_TO_UM

        # Gather component positions
        comp_pos = positions_um.detach()[pin_comp_idx]  # (N_nets, max_pins, 2)
        pin_x = comp_pos[:, :, 0] + pin_offset_x
        pin_y = comp_pos[:, :, 1] + pin_offset_y

        # Mask invalid pins with large/small values
        big = torch.tensor(1e12, dtype=torch.float32, device=self.device)
        pin_x_min = torch.where(net_mask, pin_x, big)
        pin_x_max = torch.where(net_mask, pin_x, -big)
        pin_y_min = torch.where(net_mask, pin_y, big)
        pin_y_max = torch.where(net_mask, pin_y, -big)

        bboxes = torch.stack([
            pin_x_min.min(dim=1).values.clamp(0, self.board_w_um),
            pin_y_min.min(dim=1).values.clamp(0, self.board_h_um),
            pin_x_max.max(dim=1).values.clamp(0, self.board_w_um),
            pin_y_max.max(dim=1).values.clamp(0, self.board_h_um),
        ], dim=1)  # (N_nets, 4)

        # Replace any NaN with zeros
        bboxes = torch.nan_to_num(bboxes, nan=0.0)

        return bboxes

    def _project_gradients(self, grad: Tensor, pos: Tensor) -> Tensor:
        """Zero outward-pointing gradient components for components at board edges.

        If a component is at the left edge and gradient points left (negative x),
        zero that component.  Similarly for right/top/bottom.
        """
        eps = 1.0  # 1 um tolerance
        # Left edge: x ~ 0, grad_x < 0 => zero grad_x
        at_left = pos[:, 0] <= eps
        at_right = pos[:, 0] >= self.board_w_um - eps
        at_top = pos[:, 1] <= eps
        at_bottom = pos[:, 1] >= self.board_h_um - eps

        proj = grad.clone()
        # Zero outward x-gradient at left edge
        proj[:, 0] = torch.where(at_left & (grad[:, 0] < 0), torch.zeros_like(grad[:, 0]), proj[:, 0])
        # Zero outward x-gradient at right edge
        proj[:, 0] = torch.where(at_right & (grad[:, 0] > 0), torch.zeros_like(grad[:, 0]), proj[:, 0])
        # Zero outward y-gradient at top edge
        proj[:, 1] = torch.where(at_top & (grad[:, 1] < 0), torch.zeros_like(grad[:, 1]), proj[:, 1])
        # Zero outward y-gradient at bottom edge
        proj[:, 1] = torch.where(at_bottom & (grad[:, 1] > 0), torch.zeros_like(grad[:, 1]), proj[:, 1])

        return proj

    # ------------------------------------------------------------------
    # Main placement loop
    # ------------------------------------------------------------------

    def place(self) -> Tensor:
        """Run Nesterov gradient descent and return (N, 2) positions in mm."""
        # Convert initial positions to microns
        pos = self.initial_positions_mm.clone().detach() * MM_TO_UM
        pos.requires_grad_(False)

        velocity = torch.zeros_like(pos)
        beta = self.momentum
        w_dn = self.w_dn
        gamma = self._wl_term.gamma

        # Fixed mask expanded for (N, 2) broadcasting
        fixed_2d = self._fixed_mask.unsqueeze(1).expand_as(pos)  # (N, 2)

        for it in range(self.max_iterations):
            # ---- Gamma schedule: double every gamma_step iterations ----
            if it > 0 and it % self.gamma_step == 0:
                gamma = gamma * 2.0
                self._wl_term.gamma = gamma

            # ---- RUDY congestion update ----
            if it > 0 and it % self.rudy_interval == 0:
                with torch.no_grad():
                    bboxes = self._compute_net_bboxes(pos)
                    if bboxes.shape[0] > 0:
                        demand = self._rudy.compute_demand(bboxes)
                        cong = self._rudy.congestion_ratio(demand)
                        # Resize congestion map to match density grid if needed
                        dy, dx = self._density_term.My, self._density_term.Mx
                        if cong.shape[0] == dy and cong.shape[1] == dx:
                            self._density_term.modulate_target(cong)

            # ---- Nesterov lookahead ----
            y = pos + beta * velocity  # lookahead point
            y = y.detach().requires_grad_(True)

            # ---- Compute loss at lookahead point ----
            # Set term weights
            self._wl_term.weight = self.w_wl
            self._density_term.weight = w_dn
            if self._bga_term is not None:
                self._bga_term.weight = self.w_bg
            self._near_term.weight = self.w_nr

            loss_wl = self._wl_term(y)
            loss_dn = self._density_term(y)
            loss_bg = self._bga_term(y) if self._bga_term is not None else torch.zeros((), device=self.device)
            loss_nr = self._near_term(y)

            total_loss = loss_wl + loss_dn + loss_bg + loss_nr
            total_loss.backward()

            grad = y.grad.detach().clone()  # type: ignore[union-attr]

            # ---- NaN protection ----
            if torch.isnan(grad).any():
                grad = torch.nan_to_num(grad, nan=0.0)

            # ---- Gradient clipping to prevent explosions ----
            grad_norm = grad.norm()
            max_grad = self.board_w_um * 0.1  # max 10% of board per step
            if grad_norm > max_grad:
                grad = grad * (max_grad / grad_norm)

            # ---- Zero gradients for fixed components ----
            grad = torch.where(fixed_2d, torch.zeros_like(grad), grad)

            # ---- Project gradients at board edges ----
            grad = self._project_gradients(grad, pos.detach())

            # ---- Nesterov update ----
            velocity = beta * velocity - self.lr * grad
            pos = pos.detach() + velocity

            # ---- Clamp to board bounds ----
            pos[:, 0].clamp_(0.0, self.board_w_um)
            pos[:, 1].clamp_(0.0, self.board_h_um)

            # ---- Restore fixed positions ----
            fixed_pos_um = self.initial_positions_mm * MM_TO_UM
            pos = torch.where(fixed_2d, fixed_pos_um, pos)

            # ---- Record loss ----
            loss_val = float(total_loss.detach())
            self.loss_history.append(loss_val)

            # ---- Overflow feedback: adjust w_dn ----
            overflow = self._density_term._last_overflow
            if overflow > self.target_overflow:
                w_dn = w_dn * 1.1
            elif overflow < 0.5 * self.target_overflow:
                w_dn = w_dn * 0.95

            # ---- Diagnostics every 50 iterations ----
            if it % 50 == 0:
                diag = {
                    "iteration": it,
                    "total_loss": loss_val,
                    "wl": float(loss_wl.detach()),
                    "density": float(loss_dn.detach()),
                    "bga": float(loss_bg.detach()) if self._bga_term is not None else 0.0,
                    "near": float(loss_nr.detach()),
                    "overflow": overflow,
                    "w_dn": w_dn,
                    "gamma": gamma,
                }
                self.diagnostics.append(diag)
                logger.debug(
                    "iter %4d | loss %.2f | wl %.2f | dn %.2f | bg %.2f | nr %.2f | ovfl %.3f | w_dn %.4f | gamma %.4f",
                    it, loss_val,
                    diag["wl"], diag["density"], diag["bga"], diag["near"],
                    overflow, w_dn, gamma,
                )

        # Convert back to mm
        return pos.detach() / MM_TO_UM

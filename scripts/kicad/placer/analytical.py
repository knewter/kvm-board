"""Analytical placement engine — Nesterov gradient descent with all terms.

Combines WirelengthLSE, DensityFieldPenalty, BGAEscapePenalty,
NearConstraintPenalty, and NetCrossing into a single optimisation loop
using Nesterov momentum (lookahead) gradient descent.

Features:
- Fixed-component masking (zero gradients for fixed refs)
- Projected GD: zero outward-pointing gradients at board edges
- Clamp to board bounds after each step
- Adaptive gamma schedule (doubles every gamma_step iterations)
- RUDY congestion modulation at regular intervals
- Macro halos: BGA/QFN components inflated in density term (Cypress-style)
- Net crossing penalty: differentiable crossing loss activates after density settles
- Diagnostic logging every 100 iterations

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
    macro_halo_mm : float
        Halo inflation per side for BGA/QFN components in density term.
    w_xing : float
        Net crossing penalty weight.
    xing_overflow_threshold : float
        Overflow level below which net crossing penalty activates.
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
        routing_feedback: dict = None,
        zone_pads: list[dict] = None,
        macro_halo_mm: float = 0.0,
        w_xing: float = 1.0,
        xing_overflow_threshold: float = 0.25,
    ) -> None:
        if device is None:
            self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        else:
            self.device = device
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

        # Component geometry in microns — real sizes used for preconditioning.
        # Macro halos are applied only to the density term (separate tensors).
        self._comp_widths_um = torch.tensor(
            [w * MM_TO_UM for w in comp_widths_mm], dtype=torch.float32, device=self.device
        )
        self._comp_heights_um = torch.tensor(
            [h * MM_TO_UM for h in comp_heights_mm], dtype=torch.float32, device=self.device
        )

        # Halo-inflated sizes for density term only.
        # The density term applies its own 1.2x inflation on top, so we
        # compensate: halo replaces the 1.2x for BGA/QFN components.
        # Effective density size = real * 1.2 + halo (additive, not compound).
        halo_um = macro_halo_mm * MM_TO_UM
        density_widths = self._comp_widths_um.clone()
        density_heights = self._comp_heights_um.clone()
        if halo_um > 0 and bga_indices:
            for idx in bga_indices:
                density_widths[idx] += 2 * halo_um
                density_heights[idx] += 2 * halo_um
            print(f"  Macro halos: {len(bga_indices)} BGA/QFN inflated by {macro_halo_mm:.1f}mm/side (density only)")

        # Fixed mask
        self._fixed_mask = torch.tensor(fixed_mask, dtype=torch.bool, device=self.device)

        # Default initial positions: uniform grid filling the board.
        # Spacing ≈ sqrt(board_area / N) so components are evenly distributed.
        # This avoids the density singularity that occurs when everything starts
        # at the center (density gradient explodes outward, WL gradient is zero).
        import math
        N = self.num_comps
        margin = max(board_w_mm, board_h_mm) * 0.05  # 5% margin from edges
        usable_w = board_w_mm - 2 * margin
        usable_h = board_h_mm - 2 * margin
        cols = max(1, int(math.ceil(math.sqrt(N * usable_w / usable_h))))
        rows = max(1, int(math.ceil(N / cols)))
        step_x = usable_w / max(cols, 1)
        step_y = usable_h / max(rows, 1)

        self.initial_positions_mm = torch.empty(
            (N, 2), dtype=torch.float32, device=self.device,
        )
        for i in range(N):
            col = i % cols
            row = i // cols
            self.initial_positions_mm[i, 0] = margin + step_x * (col + 0.5)
            self.initial_positions_mm[i, 1] = margin + step_y * (row + 0.5)

        # ---- Build placement terms ----

        # 1. Wirelength (LSE)
        self._netlist = netlist
        tensors = netlist.build_tensors(comp_refs, device=self.device)
        # γ = 5/max_board_dim_um for meaningful WL gradients on PCB-scale nets
        initial_gamma = 5.0 / max(self.board_w_um, self.board_h_um)
        self._wl_term = WirelengthLSE(
            pin_comp_idx=tensors["pin_comp_idx"],
            pin_offset_x=tensors["pin_offset_x"] * MM_TO_UM,  # convert mm offsets to um
            pin_offset_y=tensors["pin_offset_y"] * MM_TO_UM,
            net_mask=tensors["net_mask"],
            gamma=initial_gamma,
            board_dim_um=(self.board_w_um, self.board_h_um),
        ).to(self.device)

        # 2. Density field penalty (uses halo-inflated sizes for BGA/QFN)
        self._density_term = DensityFieldPenalty(
            board_w_um=self.board_w_um,
            board_h_um=self.board_h_um,
            comp_widths_um=density_widths,
            comp_heights_um=density_heights,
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

        # 5. Net crossing penalty (supplements RUDY congestion modulation)
        from placer.net_crossing import NetCrossing
        self._crossing_term = NetCrossing(
            pin_comp_idx=tensors["pin_comp_idx"],
            pin_offset_x=tensors["pin_offset_x"] * MM_TO_UM,
            pin_offset_y=tensors["pin_offset_y"] * MM_TO_UM,
            net_mask=tensors["net_mask"],
        ).to(self.device)
        self._w_xing_max = w_xing if w_xing is not None else 1.0
        self._xing_overflow_threshold = xing_overflow_threshold

        # 6. RUDY congestion estimator (non-differentiable, modulates density)
        self._rudy = RUDYEstimator(
            board_w_um=self.board_w_um,
            board_h_um=self.board_h_um,
            bin_size_mm=density_bin_size,
        )
        if zone_pads:
            self._rudy.set_zone_supply_mask(zone_pads, zone_clearance_factor=2.0)
            print(f"  Zone-aware RUDY: {len(zone_pads)} zone pads reduce routing supply")

        # Net tensor info for RUDY bbox computation
        self._net_tensors = tensors

        # Store net names for feedback lookup
        self._net_names = tensors.get("net_names", [])

        # 5a-c: Apply routing feedback if provided
        if routing_feedback:
            # 5a: Per-net HPWL weights
            net_weights_dict = routing_feedback.get("failed_net_weights", {})
            if net_weights_dict:
                weights = torch.ones(len(self._net_names), device=self.device)
                for i, name in enumerate(self._net_names):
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
                for bx, by, severity in congestion_bins:
                    if 0 <= by < cong_map.shape[0] and 0 <= bx < cong_map.shape[1]:
                        cong_map[by, bx] = max(cong_map[by, bx].item(), severity)
                self._density_term.modulate_target(cong_map)
                print(f"  Routing feedback: {len(congestion_bins)} congestion bins applied")

            # 5c: Zone conflict soft exclusions
            zone_conflicts = routing_feedback.get("zone_conflicts", [])
            if zone_conflicts:
                exclusions_um = [(x * MM_TO_UM, y * MM_TO_UM, r * MM_TO_UM)
                                 for x, y, r in zone_conflicts]
                self._density_term.add_soft_exclusions(exclusions_um, scale=0.3)
                print(f"  Routing feedback: {len(zone_conflicts)} zone conflict exclusions")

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
        pin_comp_idx = self._net_tensors["pin_comp_idx"]
        net_mask = self._net_tensors["net_mask"]

        if pin_comp_idx.numel() == 0:
            return torch.zeros((0, 4), dtype=torch.float32, device=self.device)

        pin_offset_x = self._net_tensors["pin_offset_x"] * MM_TO_UM
        pin_offset_y = self._net_tensors["pin_offset_y"] * MM_TO_UM

        comp_pos = positions_um.detach()[pin_comp_idx]
        pin_x = comp_pos[:, :, 0] + pin_offset_x
        pin_y = comp_pos[:, :, 1] + pin_offset_y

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
        ], dim=1)

        return torch.nan_to_num(bboxes, nan=0.0)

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
        # Synchronise GPU before timing to get accurate wall-clock measurements
        if self.device.type == 'cuda':
            torch.cuda.synchronize()

        # Convert initial positions to microns, ensure on correct device
        pos = self.initial_positions_mm.clone().detach().to(self.device) * MM_TO_UM
        pos.requires_grad_(False)

        velocity = torch.zeros_like(pos)
        beta = self.momentum
        gamma = self._wl_term.gamma

        # Fixed w_dn — no feedback loop. Both WL and density contribute
        # from iter 0 so the optimizer finds the real equilibrium.
        w_dn = 1.0
        w_nr = 0.0
        print(f"  w_dn = {w_dn:.2f} (fixed, no feedback)")

        avg_comp_w = float(self._density_term.real_widths_um.mean())
        self.lr = avg_comp_w * 0.05
        # Apply LR scale from iteration loop (lower for feedback rounds = nudge, not redesign)
        if hasattr(self, '_lr_scale') and self._lr_scale != 1.0:
            self.lr *= self._lr_scale
            print(f"  LR = {self.lr:.1f} (avg comp width = {avg_comp_w:.0f}µm, scale={self._lr_scale})")
        else:
            print(f"  LR = {self.lr:.1f} (avg comp width = {avg_comp_w:.0f}µm)")

        fixed_2d = self._fixed_mask.unsqueeze(1).expand_as(pos)

        comp_areas = self._density_term.real_widths_um * self._density_term.real_heights_um
        median_area = comp_areas.median()
        precond = 1.0 / (comp_areas + median_area)
        precond = precond / precond.mean()
        precond_2d = precond.unsqueeze(1).expand_as(pos)

        for it in range(self.max_iterations):

            # ---- Gamma schedule: double every gamma_step iterations ----
            if it > 0 and it % max(self.gamma_step, 400) == 0:
                gamma = gamma * 2.0
                self._wl_term.gamma = gamma

            # ---- RUDY congestion update ----
            if it % self.rudy_interval == 0:
                with torch.no_grad():
                    bboxes = self._compute_net_bboxes(pos)
                    if bboxes.shape[0] > 0:
                        demand = self._rudy.compute_demand(bboxes)
                        cong = self._rudy.congestion_ratio(demand)
                        dy, dx = self._density_term.My, self._density_term.Mx
                        if cong.shape[0] == dy and cong.shape[1] == dx:
                            self._density_term.modulate_target(cong)

            # ---- Nesterov lookahead ----
            y = pos + beta * velocity
            y = y.detach().requires_grad_(True)

            # ---- Compute per-term gradients ----
            loss_wl = self._wl_term(y)
            grad_wl = torch.autograd.grad(loss_wl, y, retain_graph=True)[0]

            loss_dn = self._density_term(y)
            grad_dn = torch.autograd.grad(loss_dn, y, retain_graph=True)[0]  # DCT: raw grad is repulsive

            loss_nr = self._near_term(y)
            grad_nr = torch.autograd.grad(loss_nr, y, retain_graph=True)[0]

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

            total_loss = loss_wl + w_dn * loss_dn + w_nr * loss_nr + w_xing * loss_xing

            # ---- NaN protection ----
            grad_wl = torch.nan_to_num(grad_wl, nan=0.0)
            grad_dn = torch.nan_to_num(grad_dn, nan=0.0)
            grad_nr = torch.nan_to_num(grad_nr, nan=0.0)

            # ---- Global gradient normalization ----
            wl_norm = grad_wl.norm().clamp(min=1e-6)
            dn_norm = grad_dn.norm().clamp(min=1e-6)
            nr_norm = grad_nr.norm().clamp(min=1e-6)
            xing_norm = grad_xing.norm().clamp(min=1e-6)

            grad = (grad_wl
                    + w_dn * (wl_norm / dn_norm) * grad_dn
                    + w_nr * (wl_norm / nr_norm) * grad_nr
                    + w_xing * (wl_norm / xing_norm) * grad_xing)

            # ---- Per-component preconditioning ----
            grad = grad * precond_2d

            # ---- Clip combined gradient ----
            grad_norm = grad.norm()
            max_grad = self.board_w_um * 0.05
            if grad_norm > max_grad:
                grad = grad * (max_grad / grad_norm)

            # ---- Zero gradients for fixed components ----
            grad = torch.where(fixed_2d, torch.zeros_like(grad), grad)

            # ---- Project gradients at board edges ----
            grad = self._project_gradients(grad, pos.detach())

            # ---- Nesterov update ----
            velocity = beta * velocity - self.lr * grad
            pos_unclamped = pos.detach() + velocity

            # ---- Clamp + zero velocity at edges ----
            pos = pos_unclamped.clone()
            pos[:, 0].clamp_(0.0, self.board_w_um)
            pos[:, 1].clamp_(0.0, self.board_h_um)
            clamped = (pos != pos_unclamped)
            velocity[clamped] = 0.0

            # ---- Restore fixed positions ----
            fixed_pos_um = self.initial_positions_mm.to(self.device) * MM_TO_UM
            pos = torch.where(fixed_2d, fixed_pos_um, pos)

            # ---- Record loss ----
            loss_val = float(total_loss.detach())
            self.loss_history.append(loss_val)

            overflow = self._density_term._last_overflow

            # ---- Diagnostics every 100 iterations ----
            if it % 100 == 0:
                # Compute per-term gradient norms (separate forward+backward per term)
                wl_grad_norm = dn_grad_norm = bg_grad_norm = nr_grad_norm = 0.0
                try:
                    y2 = pos.clone().detach().requires_grad_(True)
                    l_wl = self._wl_term(y2); l_wl.backward()
                    wl_grad_norm = float(y2.grad.norm()); del y2

                    y2 = pos.clone().detach().requires_grad_(True)
                    l_dn = self._density_term(y2); l_dn.backward()
                    dn_grad_norm = float(y2.grad.norm()); del y2

                    if self._bga_term is not None:
                        y2 = pos.clone().detach().requires_grad_(True)
                        l_bg = self._bga_term(y2); l_bg.backward()
                        bg_grad_norm = float(y2.grad.norm()); del y2

                    y2 = pos.clone().detach().requires_grad_(True)
                    l_nr = self._near_term(y2); l_nr.backward()
                    nr_grad_norm = float(y2.grad.norm()); del y2
                except Exception:
                    pass  # gradient norms are diagnostic, don't crash on failure

                # Position statistics
                pos_mm = pos.detach() / MM_TO_UM
                movable_pos = pos_mm[~self._fixed_mask]
                pos_mean_x = float(movable_pos[:, 0].mean())
                pos_mean_y = float(movable_pos[:, 1].mean())
                pos_std_x = float(movable_pos[:, 0].std())
                pos_std_y = float(movable_pos[:, 1].std())
                pos_min_x = float(movable_pos[:, 0].min())
                pos_max_x = float(movable_pos[:, 0].max())
                pos_min_y = float(movable_pos[:, 1].min())
                pos_max_y = float(movable_pos[:, 1].max())

                # Per-component gradient analysis (current step's grad)
                grad_magnitudes = grad.norm(dim=1)
                movable_grad = grad_magnitudes[~self._fixed_mask]
                avg_displacement = float((self.lr * movable_grad).mean())
                max_displacement = float((self.lr * movable_grad).max())

                # Velocity magnitude
                vel_magnitudes = velocity.norm(dim=1)
                movable_vel = vel_magnitudes[~self._fixed_mask]

                print(
                    f"    pos: x=[{pos_min_x:.1f}..{pos_max_x:.1f}] y=[{pos_min_y:.1f}..{pos_max_y:.1f}] "
                    f"mean=({pos_mean_x:.1f},{pos_mean_y:.1f}) std=({pos_std_x:.1f},{pos_std_y:.1f}) "
                    f"| avg_disp={avg_displacement:.0f}µm max_disp={max_displacement:.0f}µm "
                    f"| avg_vel={float(movable_vel.mean()):.0f}"
                )

                diag = {
                    "iteration": it,
                    "total_loss": loss_val,
                    "wl": float(loss_wl.detach()),
                    "density": float(loss_dn.detach()),
                    "bga": 0.0,
                    "near": float(loss_nr.detach()),
                    "net_crossings": float(loss_xing.detach()) if w_xing > 0 else 0.0,
                    "w_xing": w_xing,
                    "overflow": overflow,
                    "w_dn": w_dn,
                    "gamma": gamma,
                    "grad_norm_wl": wl_grad_norm,
                    "grad_norm_dn": dn_grad_norm,
                    "grad_norm_bg": bg_grad_norm,
                    "grad_norm_nr": nr_grad_norm,
                    "grad_norm_total": float(grad_norm),
                    "pos_mean_x": pos_mean_x,
                    "pos_mean_y": pos_mean_y,
                    "pos_std_x": pos_std_x,
                    "pos_std_y": pos_std_y,
                    "avg_displacement_um": avg_displacement,
                    "max_displacement_um": max_displacement,
                    "lr": self.lr,
                }
                self.diagnostics.append(diag)
                print(
                    f"  iter {it:4d} | loss {loss_val:12.1f} | wl {diag['wl']:12.1f} | dn {diag['density']:10.1f} "
                    f"| ovfl {overflow:.3f} | w_dn {w_dn:.6f} | γ {gamma:.2e} "
                    f"| ‖∇wl‖ {wl_grad_norm:.1f} | ‖∇dn‖ {dn_grad_norm:.1f}"
                )

        # Dump diagnostics to CSV + PNG
        if self.diagnostics:
            import csv
            # Write to both /tmp and site/public/pcb for dev server access
            import os as _os
            site_pcb = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.dirname(
                _os.path.dirname(_os.path.abspath(__file__))))), "site", "public", "pcb")
            csv_path = "/tmp/placer_diagnostics.csv"
            if _os.path.isdir(site_pcb):
                csv_path = _os.path.join(site_pcb, "placer_diagnostics.csv")
            with open(csv_path, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=self.diagnostics[0].keys())
                writer.writeheader()
                writer.writerows(self.diagnostics)
            print(f"  Diagnostics CSV: {csv_path}")
            self._save_plots()

        # Synchronise GPU before final transfer
        if self.device.type == 'cuda':
            torch.cuda.synchronize()

        # Convert back to mm, always return on CPU
        positions_mm = pos.detach().cpu() / MM_TO_UM
        return positions_mm

    def _save_plots(self):
        """Generate diagnostic PNG with convergence curves."""
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            d = self.diagnostics
            iters = [x["iteration"] for x in d]

            fig, axes = plt.subplots(2, 3, figsize=(18, 10))
            fig.suptitle("Analytical Placer Diagnostics", fontsize=14)

            # 1. Total loss
            axes[0, 0].semilogy(iters, [x["total_loss"] for x in d])
            axes[0, 0].set_title("Total Loss"); axes[0, 0].set_xlabel("iter")

            # 2. Per-term losses
            axes[0, 1].semilogy(iters, [x["wl"] for x in d], label="WL")
            axes[0, 1].semilogy(iters, [max(x["density"], 1e-10) for x in d], label="DN")
            axes[0, 1].semilogy(iters, [max(x["bga"], 1e-10) for x in d], label="BGA")
            axes[0, 1].semilogy(iters, [max(x["near"], 1e-10) for x in d], label="NR")
            axes[0, 1].legend(fontsize=8); axes[0, 1].set_title("Per-Term Losses"); axes[0, 1].set_xlabel("iter")

            # 3. Overflow
            axes[0, 2].plot(iters, [x["overflow"] for x in d])
            axes[0, 2].axhline(y=self.target_overflow, color='r', linestyle='--', label=f'target={self.target_overflow}')
            axes[0, 2].legend(); axes[0, 2].set_title("Density Overflow"); axes[0, 2].set_xlabel("iter")

            # 4. w_dn (density weight)
            axes[1, 0].semilogy(iters, [x["w_dn"] for x in d])
            axes[1, 0].set_title("Density Weight (w_dn)"); axes[1, 0].set_xlabel("iter")

            # 5. Gradient norms
            if "grad_norm_wl" in d[0]:
                axes[1, 1].semilogy(iters, [max(x.get("grad_norm_wl", 1e-10), 1e-10) for x in d], label="∇WL")
                axes[1, 1].semilogy(iters, [max(x.get("grad_norm_dn", 1e-10), 1e-10) for x in d], label="∇DN")
                axes[1, 1].semilogy(iters, [max(x.get("grad_norm_total", 1e-10), 1e-10) for x in d], label="∇total")
                axes[1, 1].legend(fontsize=8)
            axes[1, 1].set_title("Gradient Norms"); axes[1, 1].set_xlabel("iter")

            # 6. γ schedule
            axes[1, 2].semilogy(iters, [x["gamma"] for x in d])
            axes[1, 2].set_title("γ (LSE smoothing)"); axes[1, 2].set_xlabel("iter")

            plt.tight_layout()
            png_path = "/tmp/placer_diagnostics.png"
            plt.savefig(png_path, dpi=150)
            plt.close()
            print(f"  Diagnostics PNG: {png_path}")
        except ImportError:
            print("  (matplotlib not available, skipping PNG)")

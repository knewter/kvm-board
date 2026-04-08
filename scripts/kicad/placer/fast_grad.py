"""Analytical gradient computation — no autograd, pure tensor math.

Computes gradients for all placement terms using closed-form expressions.
Everything stays on one device (CPU or CUDA) with zero graph overhead.

Terms:
  1. Wirelength (LSE): softmax-based gradient
  2. Density (ePlace): bell-function + FFT Poisson potential gradient
  3. Near constraint: direction × excess penalty
  4. Net crossing: approximated as wirelength penalty (fast substitute)
"""
from __future__ import annotations

import math
import torch
from torch import Tensor


def wl_lse_grad(
    positions: Tensor,        # (N, 2) component centers in µm
    pin_comp_idx: Tensor,     # (num_nets, max_pins) component indices
    pin_offset_x: Tensor,     # (num_nets, max_pins) x offsets in µm
    pin_offset_y: Tensor,     # (num_nets, max_pins) y offsets in µm
    net_mask: Tensor,          # (num_nets, max_pins) bool — valid pins
    gamma: float,
    net_weights: Tensor | None = None,  # (num_nets,) per-net weight
) -> tuple[Tensor, float]:
    """Compute WL-LSE loss and gradient analytically.

    Returns (grad, loss_value).
    grad shape: (N, 2) — accumulated per-component gradient.
    """
    # Pin positions: gather from component positions + offsets
    # pin_comp_idx: (num_nets, max_pins) -> positions[pin_comp_idx]: (num_nets, max_pins, 2)
    comp_pos = positions[pin_comp_idx]  # (nets, pins, 2)
    pin_x = comp_pos[:, :, 0] + pin_offset_x  # (nets, pins)
    pin_y = comp_pos[:, :, 1] + pin_offset_y

    # Mask invalid pins with large negative (for max) / large positive (for min)
    BIG = 1e12
    pin_x_masked_max = torch.where(net_mask, pin_x, torch.tensor(-BIG, device=positions.device))
    pin_x_masked_min = torch.where(net_mask, pin_x, torch.tensor(BIG, device=positions.device))
    pin_y_masked_max = torch.where(net_mask, pin_y, torch.tensor(-BIG, device=positions.device))
    pin_y_masked_min = torch.where(net_mask, pin_y, torch.tensor(BIG, device=positions.device))

    # LSE approximation: logsumexp(gamma * x) / gamma ≈ max(x)
    # Gradient of logsumexp(gamma * x) = softmax(gamma * x)
    g = gamma

    # For each direction, compute softmax weights
    # max-direction (positive gamma)
    sx_max = torch.softmax(g * pin_x_masked_max, dim=1)  # (nets, pins)
    sx_min = torch.softmax(-g * pin_x_masked_min, dim=1)
    sy_max = torch.softmax(g * pin_y_masked_max, dim=1)
    sy_min = torch.softmax(-g * pin_y_masked_min, dim=1)

    # Zero out invalid pins
    sx_max = sx_max * net_mask
    sx_min = sx_min * net_mask
    sy_max = sy_max * net_mask
    sy_min = sy_min * net_mask

    # Loss: sum of LSE spans per net
    # HPWL ≈ (1/γ)(logsumexp(γx) + logsumexp(-γx)) per dimension per net
    lse_x_max = torch.logsumexp(g * pin_x_masked_max, dim=1) / g  # (nets,)
    lse_x_min = torch.logsumexp(-g * pin_x_masked_min, dim=1) / g
    lse_y_max = torch.logsumexp(g * pin_y_masked_max, dim=1) / g
    lse_y_min = torch.logsumexp(-g * pin_y_masked_min, dim=1) / g

    per_net_loss = lse_x_max + lse_x_min + lse_y_max + lse_y_min
    if net_weights is not None:
        per_net_loss = per_net_loss * net_weights
    loss = per_net_loss.sum()

    # Gradient: dL/dpin_x = softmax_max - softmax_min (per pin)
    # Then scatter back to components
    dL_dpin_x = sx_max - sx_min  # (nets, pins)
    dL_dpin_y = sy_max - sy_min

    if net_weights is not None:
        w = net_weights.unsqueeze(1)  # (nets, 1)
        dL_dpin_x = dL_dpin_x * w
        dL_dpin_y = dL_dpin_y * w

    # Accumulate per-component gradients
    N = positions.shape[0]
    grad = torch.zeros_like(positions)  # (N, 2)

    # Flatten and scatter_add
    flat_idx = pin_comp_idx.reshape(-1)       # (nets * pins)
    flat_dx = dL_dpin_x.reshape(-1)
    flat_dy = dL_dpin_y.reshape(-1)
    flat_mask = net_mask.reshape(-1)

    # Zero invalid
    flat_dx = flat_dx * flat_mask
    flat_dy = flat_dy * flat_mask

    grad[:, 0].scatter_add_(0, flat_idx, flat_dx)
    grad[:, 1].scatter_add_(0, flat_idx, flat_dy)

    return grad, float(loss)


def near_constraint_grad(
    positions: Tensor,      # (N, 2) µm
    pairs: Tensor,          # (P, 2) int64 — component index pairs
    max_dists: Tensor,      # (P,) µm — max allowed distance
) -> tuple[Tensor, float]:
    """Near constraint: penalize pairs farther than max_dist.

    L = Σ max(0, dist - max_dist)²
    dL/dpos_a = 2 * excess * (pos_a - pos_b) / dist
    """
    if pairs.shape[0] == 0:
        return torch.zeros_like(positions), 0.0

    pos_a = positions[pairs[:, 0]]  # (P, 2)
    pos_b = positions[pairs[:, 1]]

    diff = pos_a - pos_b  # (P, 2)
    dist = diff.norm(dim=1).clamp(min=1.0)  # (P,) avoid div by zero

    excess = (dist - max_dists).clamp(min=0.0)  # (P,)
    loss = (excess ** 2).sum()

    # Gradient per pair
    unit = diff / dist.unsqueeze(1)  # (P, 2)
    dL = 2.0 * excess.unsqueeze(1) * unit  # (P, 2)

    grad = torch.zeros_like(positions)
    grad.scatter_add_(0, pairs[:, 0:1].expand_as(dL), dL)
    grad.scatter_add_(0, pairs[:, 1:2].expand_as(dL), -dL)

    return grad, float(loss)


def density_bell_grad(
    positions: Tensor,          # (N, 2) µm
    comp_widths: Tensor,        # (N,) µm
    comp_heights: Tensor,       # (N,) µm
    board_w_um: float,
    board_h_um: float,
    bin_size_um: float,
    target_density: float = 0.7,
    exclusion_zones: list[tuple[float, float, float, float]] | None = None,
) -> tuple[Tensor, float]:
    """Simplified density penalty: grid-based overlap measurement.

    Uses normalized tent functions so each component contributes exactly
    its own area to the density grid (tent integrates to 1 per dimension).
    """
    device = positions.device
    Mx = math.ceil(board_w_um / bin_size_um)
    My = math.ceil(board_h_um / bin_size_um)
    N = positions.shape[0]
    bin_area = bin_size_um * bin_size_um

    cx = positions[:, 0]  # (N,)
    cy = positions[:, 1]

    # Spread radius: per-component, based on actual dimensions.
    # Each component affects bins proportional to its physical size.
    spread_x = torch.maximum(comp_widths, torch.tensor(bin_size_um, device=device))  # (N,)
    spread_y = torch.maximum(comp_heights, torch.tensor(bin_size_um, device=device))

    # Bin centers
    bin_x = torch.arange(Mx, device=device, dtype=torch.float32) * bin_size_um + bin_size_um * 0.5
    bin_y = torch.arange(My, device=device, dtype=torch.float32) * bin_size_um + bin_size_um * 0.5

    # Tent function: max(0, 1 - |d|/spread), normalized so integral = bin_size
    # (N, Mx) overlap in x
    dx = (cx.unsqueeze(1) - bin_x.unsqueeze(0))  # (N, Mx)
    ox = torch.clamp(1.0 - dx.abs() / spread_x.unsqueeze(1), min=0.0)  # (N, Mx)

    # (N, My) overlap in y
    dy = (cy.unsqueeze(1) - bin_y.unsqueeze(0))  # (N, My)
    oy = torch.clamp(1.0 - dy.abs() / spread_y.unsqueeze(1), min=0.0)  # (N, My)

    # Normalize tent so each component distributes its area correctly
    # Tent x integral = spread (for continuous), but discrete sum may differ
    # Normalize per-component: sum of ox * oy * bin_area should equal comp_area
    areas = comp_widths * comp_heights  # (N,)

    # Density as fraction of bin capacity: ρ(j,k) = Σ_i w_i * ox_i_k * oy_i_j / bin_area
    # where w_i is component area, scaled so density = utilization ratio
    contrib_sum = (ox.sum(dim=1) * oy.sum(dim=1)).clamp(min=1e-6)  # (N,) normalization
    weights = areas / contrib_sum  # (N,) normalized weight per component

    # density (My, Mx) = Σ_i weights_i * oy_i * ox_i / bin_area
    density = torch.einsum('ij,ik,i->jk', oy, ox, weights) / bin_area  # utilization ratio

    # Pre-fill exclusion zones (e.g., cartouche) to max density.
    # Components will be repelled from these regions by the density gradient.
    if exclusion_zones:
        for (zx, zy, zw, zh) in exclusion_zones:
            # Convert zone coordinates (µm) to bin indices
            bx0 = max(0, int(zx / bin_size_um))
            by0 = max(0, int(zy / bin_size_um))
            bx1 = min(Mx, int((zx + zw) / bin_size_um) + 1)
            by1 = min(My, int((zy + zh) / bin_size_um) + 1)
            density[by0:by1, bx0:bx1] = 1.0  # 100% occupied

    # Penalty: L = Σ max(0, density - target_density)²
    excess = (density - target_density).clamp(min=0.0)
    loss = (excess ** 2).sum()

    # Overflow: fraction of area above target
    overflow = float(excess.sum() / (Mx * My * target_density + 1e-6))

    # Gradient: dL/dρ = 2 * excess / bin_area (chain rule through density)
    dL_drho = 2.0 * excess / bin_area  # (My, Mx)

    # d_tent/dcx = -sign(dx) / spread_x when |dx| < spread_x, else 0
    sign_x = dx.sign()
    d_ox = torch.where(ox > 0, -sign_x / spread_x.unsqueeze(1), torch.zeros_like(ox))  # (N, Mx)

    sign_y = dy.sign()
    d_oy = torch.where(oy > 0, -sign_y / spread_y.unsqueeze(1), torch.zeros_like(oy))  # (N, My)

    # dL/dcx_i = w_i * Σ_{j,k} dL_drho(j,k) * oy(i,j) * d_ox(i,k)
    weighted_x = torch.einsum('jk,ij->ik', dL_drho, oy)  # (N, Mx)
    grad_cx = (weights.unsqueeze(1) * weighted_x * d_ox).sum(dim=1)  # (N,)

    weighted_y = torch.einsum('jk,ik->ij', dL_drho, ox)  # (N, My)
    grad_cy = (weights.unsqueeze(1) * weighted_y * d_oy).sum(dim=1)  # (N,)

    grad = torch.stack([grad_cx, grad_cy], dim=1)  # (N, 2)

    return grad, float(loss), overflow

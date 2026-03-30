"""Differentiable half-perimeter wirelength via log-sum-exp.

WirelengthLSE is a PyTorch nn.Module that computes a smooth, differentiable
approximation of HPWL for all signal nets simultaneously.

For each net:
    WL ≈ (1/γ) * [logsumexp(γ·x) + logsumexp(-γ·x)
                  + logsumexp(γ·y) + logsumexp(-γ·y)]

As γ → ∞ this recovers exact HPWL; smaller γ gives a smoother landscape.
All coordinates are in microns internally.
"""
from __future__ import annotations

import torch
import torch.nn as nn
from torch import Tensor


class WirelengthLSE(nn.Module):
    """Differentiable HPWL via log-sum-exp over all signal nets.

    Parameters
    ----------
    pin_comp_idx : Tensor, shape (num_nets, max_pins), int64
        Component index for each pin, from Netlist.build_tensors().
    pin_offset_x : Tensor, shape (num_nets, max_pins), float32
        Pad x offset from component center in the same units as the
        positions tensor passed to forward() (microns).
    pin_offset_y : Tensor, shape (num_nets, max_pins), float32
        Pad y offset from component center, same units.
    net_mask : Tensor, shape (num_nets, max_pins), bool
        True for valid pins; False for padding slots.
    gamma : float
        Smoothing parameter.  Higher → closer to exact HPWL.
    board_dim_um : tuple[float, float]
        (width_um, height_um) of the board — stored for normalisation /
        reporting but not used in the forward pass.
    """

    def __init__(
        self,
        pin_comp_idx: Tensor,
        pin_offset_x: Tensor,
        pin_offset_y: Tensor,
        net_mask: Tensor,
        gamma: float,
        board_dim_um: tuple[float, float],
    ) -> None:
        super().__init__()

        self.register_buffer("pin_comp_idx", pin_comp_idx)
        self.register_buffer("pin_offset_x", pin_offset_x)
        self.register_buffer("pin_offset_y", pin_offset_y)
        self.register_buffer("net_mask", net_mask)
        self.register_buffer("net_weights", torch.ones(pin_comp_idx.shape[0], dtype=torch.float32))

        self.gamma = float(gamma)
        self.board_dim_um = board_dim_um

        # Scalar weight so the caller can scale this term in a combined loss.
        self.weight: float = 1.0
        self._last_value: float = 0.0

    # ------------------------------------------------------------------
    # Forward pass
    # ------------------------------------------------------------------

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total differentiable wirelength.

        Parameters
        ----------
        positions : Tensor, shape (num_components, 2), float32
            Component centre positions in microns; must require grad if you
            want gradients.

        Returns
        -------
        Tensor
            Scalar total wirelength (sum over all signal nets).
        """
        # --- 1. Gather component positions for every pin ---
        # pin_comp_idx: (num_nets, max_pins)
        # positions:    (num_components, 2)
        # comp_pos:     (num_nets, max_pins, 2)
        comp_pos = positions[self.pin_comp_idx]  # gather rows

        # --- 2. Compute absolute pin coordinates ---
        # pin_offset_x/y: (num_nets, max_pins)  → unsqueeze to broadcast
        pin_x = comp_pos[:, :, 0] + self.pin_offset_x  # (num_nets, max_pins)
        pin_y = comp_pos[:, :, 1] + self.pin_offset_y

        # --- 3. Mask padding slots ---
        # Replace padding entries with -inf so they don't affect logsumexp.
        # net_mask: True for valid pins.
        neg_inf = torch.full((), float("-inf"), dtype=pin_x.dtype, device=pin_x.device)

        # Mask both signs independently: padding slots must be -inf in every
        # direction so they never contribute to logsumexp.
        pin_x_masked  = torch.where(self.net_mask, pin_x,  neg_inf)
        pin_nx_masked = torch.where(self.net_mask, -pin_x, neg_inf)
        pin_y_masked  = torch.where(self.net_mask, pin_y,  neg_inf)
        pin_ny_masked = torch.where(self.net_mask, -pin_y, neg_inf)

        gamma = self.gamma

        # --- 4. log-sum-exp in all four directions, scaled by γ ---
        # torch.logsumexp is numerically stable.
        # (1/γ) * [lse(γx) + lse(-γx) + lse(γy) + lse(-γy)]  per net
        lse_px = torch.logsumexp(gamma * pin_x_masked,  dim=1)   # (num_nets,)
        lse_nx = torch.logsumexp(gamma * pin_nx_masked, dim=1)
        lse_py = torch.logsumexp(gamma * pin_y_masked,  dim=1)
        lse_ny = torch.logsumexp(gamma * pin_ny_masked, dim=1)

        # --- 5. WL per net and total ---
        wl_per_net = (1.0 / gamma) * (lse_px + lse_nx + lse_py + lse_ny)
        wl_per_net = wl_per_net * self.net_weights  # per-net routing feedback weight
        total = wl_per_net.sum()

        self._last_value = float(total.detach())
        return total * self.weight

    # ------------------------------------------------------------------
    # Utilities
    # ------------------------------------------------------------------

    def set_net_weights(self, weights: Tensor) -> None:
        """Set per-net HPWL weight multipliers.

        Parameters
        ----------
        weights : Tensor, shape (num_nets,)
            Weight per net. Default is 1.0 for all nets.
        """
        self.net_weights = weights.to(self.net_weights.device)

    def report(self) -> dict:
        """Return a summary dict for logging / diagnostics."""
        return {
            "value": self._last_value,
            "num_nets": int(self.pin_comp_idx.shape[0]),
            "gamma": self.gamma,
            "weight": self.weight,
            "board_dim_um": self.board_dim_um,
        }

"""Near-constraint soft penalty — quadratic penalty for components too far apart.

When a placement constraint requires two components to be within max_distance of
each other (e.g. a decoupling cap near its IC's power pin), this module adds a
differentiable quadratic penalty for every pair that exceeds its limit.

    excess_k = max(0, dist(A_k, B_k) - max_dist_k)
    penalty   = Σ_k  excess_k²

All coordinates and distances are in **microns** (consistent with WirelengthLSE).
"""
from __future__ import annotations

import torch
import torch.nn as nn
from torch import Tensor


class NearConstraintPenalty(nn.Module):
    """Quadratic soft penalty for near-constraint violations.

    Parameters
    ----------
    pairs : Tensor, shape (K, 2), int64
        Component index pairs.  Each row [a, b] specifies that component *a*
        and component *b* must be within ``max_distances_um[k]`` of each other.
    max_distances_um : Tensor, shape (K,), float32
        Maximum allowed distance for each pair in microns.
    """

    def __init__(
        self,
        pairs: Tensor,
        max_distances_um: Tensor,
    ) -> None:
        super().__init__()

        self.register_buffer("pairs", pairs.long())
        self.register_buffer("max_distances_um", max_distances_um.float())

        self.weight: float = 1.0
        self._last_value: float = 0.0

    # ------------------------------------------------------------------
    # Forward pass
    # ------------------------------------------------------------------

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total near-constraint penalty.

        Parameters
        ----------
        positions : Tensor, shape (num_components, 2), float32
            Component centre positions in microns; must require_grad for
            gradients to flow back to the placer.

        Returns
        -------
        Tensor
            Scalar non-negative penalty.
        """
        if self.pairs.shape[0] == 0:  # type: ignore[union-attr]
            self._last_value = 0.0
            # Return a zero that's part of the computation graph (for autograd)
            return (positions * 0).sum()

        pairs = self.pairs.to(device=positions.device)              # type: ignore[union-attr]
        max_dists = self.max_distances_um.to(device=positions.device)  # type: ignore[union-attr]

        # Gather positions for each side of every pair
        # pos_a, pos_b: (K, 2)
        pos_a = positions[pairs[:, 0]]
        pos_b = positions[pairs[:, 1]]

        # Euclidean distance per pair: (K,)
        diff = pos_a - pos_b
        dist = diff.norm(p=2, dim=1)  # (K,)

        # Excess beyond max distance: (K,)
        excess = torch.clamp(dist - max_dists, min=0.0)

        # Quadratic penalty: sum of excess²
        total = (excess * excess).sum()

        self._last_value = float(total.detach())
        return total * self.weight

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------

    def report(self) -> dict:
        """Return a summary dict for logging / diagnostics."""
        return {
            "value": self._last_value,
            "num_pairs": int(self.pairs.shape[0]),  # type: ignore[union-attr]
            "weight": self.weight,
        }

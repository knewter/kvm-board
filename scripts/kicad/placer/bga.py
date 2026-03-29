"""BGA escape penalty — annular keep-out around BGA components.

Any non-BGA component that falls inside the escape annulus of a BGA receives a
quadratic penalty proportional to how far it has penetrated.  This nudges the
placer to keep passive and small-signal components outside the via-escape zone
that BGA fan-out requires.

All coordinates are in **microns** (consistent with WirelengthLSE /
DensityFieldPenalty).
"""
from __future__ import annotations

import torch
import torch.nn as nn
from torch import Tensor


class BGAEscapePenalty(nn.Module):
    """Annular keep-out penalty for BGA components.

    For every BGA *b* and every non-BGA component *i*:

        penalty_bi = max(0, R_escape_b - dist(pos_i, center_b))²

    The total penalty is the sum of all penalty_bi terms.

    Parameters
    ----------
    bga_centers_um : Tensor, shape (num_bgas, 2), float32
        Fixed BGA centre positions in microns.  These do NOT move during
        placement (BGAs are typically fixed anchor components).
    bga_radii_um : Tensor, shape (num_bgas,), float32
        Physical BGA radius (half the package diagonal / 2) in microns.
        Stored for reference / reporting but not used in the penalty calc.
    escape_radii_um : Tensor, shape (num_bgas,), float32
        Escape-zone radius for each BGA in microns.  Components closer than
        this distance to the BGA centre receive a penalty.
    bga_comp_indices : Tensor, shape (num_bgas,), int64
        Index of each BGA component in the positions tensor passed to
        forward().  Used to skip the BGA itself when computing distances.
    """

    def __init__(
        self,
        bga_centers_um: Tensor,
        bga_radii_um: Tensor,
        escape_radii_um: Tensor,
        bga_comp_indices: Tensor,
    ) -> None:
        super().__init__()

        self.register_buffer("bga_centers_um", bga_centers_um.float())
        self.register_buffer("bga_radii_um", bga_radii_um.float())
        self.register_buffer("escape_radii_um", escape_radii_um.float())
        self.register_buffer("bga_comp_indices", bga_comp_indices.long())

        self.weight: float = 1.0
        self._last_value: float = 0.0

    # ------------------------------------------------------------------
    # Forward pass
    # ------------------------------------------------------------------

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total BGA escape penalty.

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
        num_comps = positions.shape[0]
        device = positions.device
        bga_indices_set = set(int(idx) for idx in self.bga_comp_indices)

        total = torch.zeros((), device=device, dtype=positions.dtype)

        bga_centers = self.bga_centers_um.to(device=device)    # type: ignore[union-attr]
        escape_radii = self.escape_radii_um.to(device=device)  # type: ignore[union-attr]
        bga_comp_idx = self.bga_comp_indices.to(device=device) # type: ignore[union-attr]

        num_bgas = bga_centers.shape[0]

        for b in range(num_bgas):
            center = bga_centers[b]       # (2,)
            r_esc = escape_radii[b]       # scalar
            bga_self_idx = int(bga_comp_idx[b])

            for i in range(num_comps):
                # Skip the BGA component itself
                if i == bga_self_idx:
                    continue

                diff = positions[i] - center          # (2,)
                dist = diff.norm(p=2)                 # scalar
                excess = torch.clamp(r_esc - dist, min=0.0)
                total = total + excess * excess

        self._last_value = float(total.detach())
        return total * self.weight

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------

    def report(self) -> dict:
        """Return a summary dict for logging / diagnostics."""
        return {
            "value": self._last_value,
            "num_bgas": int(self.bga_comp_indices.shape[0]),
            "weight": self.weight,
        }

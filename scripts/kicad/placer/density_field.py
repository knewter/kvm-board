"""Electric-field density penalty via FFT Poisson solve (ePlace algorithm).

Bell-shaped basis functions distribute component area across a grid.  A 2-D
FFT Poisson solve then computes the electrostatic potential φ.  Components in
dense regions receive gradients that push them toward empty space.

Reference: Lu et al., "ePlace: Electrostatics-Based Placement Using Fast
Fourier Transform and Nesterov's Method" (TODAES 2015).

All positions are passed in **microns** (consistent with WirelengthLSE).
bin_size is given in **mm** and converted to µm internally.
"""
from __future__ import annotations

import math
import torch
import torch.nn as nn
from torch import Tensor


class DensityFieldPenalty(nn.Module):
    """ePlace electric-field density penalty.

    Parameters
    ----------
    board_w_um : float
        Board width in microns.
    board_h_um : float
        Board height in microns.
    comp_widths_um : Tensor, shape (num_components,), float32
        Width of each component in microns.
    comp_heights_um : Tensor, shape (num_components,), float32
        Height of each component in microns.
    bin_size_mm : float
        Size of each density bin in mm (converted to µm internally).
    target_density : float
        Target utilisation ratio per bin (0 < ρ_target ≤ 1).
    """

    def __init__(
        self,
        board_w_um: float,
        board_h_um: float,
        comp_widths_um: Tensor,
        comp_heights_um: Tensor,
        bin_size_mm: float = 2.0,
        target_density: float = 0.7,
    ) -> None:
        super().__init__()

        self.board_w_um = float(board_w_um)
        self.board_h_um = float(board_h_um)

        bin_size_um = bin_size_mm * 1_000.0
        self.bin_size_um = bin_size_um

        self.Mx = math.ceil(board_w_um / bin_size_um)
        self.My = math.ceil(board_h_um / bin_size_um)

        # Cell inflation: components appear 20% larger in density computation
        # so the optimizer leaves more clearance. Real sizes used for legalization.
        self.inflation = 1.2
        self.register_buffer("comp_widths_um", (comp_widths_um * self.inflation).float())
        self.register_buffer("comp_heights_um", (comp_heights_um * self.inflation).float())
        # Store real sizes for area computation in loss (charge = real area)
        self.register_buffer("real_widths_um", comp_widths_um.float())
        self.register_buffer("real_heights_um", comp_heights_um.float())

        # ρ_target grid — starts uniform, can be modified by set_exclusion / modulate_target
        rho_target = torch.full((self.My, self.Mx), target_density, dtype=torch.float32)
        self.register_buffer("rho_target", rho_target)

        # Precompute DCT eigenvalues for Neumann-BC Poisson solve.
        # DCT encodes zero-gradient (Neumann) boundary conditions, which means
        # no force pushes components toward or through the board edges.
        # This replaces the DFT/FFT solve which used periodic BCs (wrapping
        # the board as a torus, creating phantom edge forces).
        ev = self._dct_eigenvalues(self.My, self.Mx)
        self.register_buffer("eigenvalues", ev)

        self.weight: float = 1.0
        self._last_value: float = 0.0
        self._last_overflow: float = 0.0

    # ------------------------------------------------------------------
    # Geometry helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _dct_eigenvalues(My: int, Mx: int) -> Tensor:
        """Eigenvalues for the DCT-based Neumann-BC Poisson solver.

        For DCT-II: λ(i,j) = 2·(cos(π·i/My) - 1) + 2·(cos(π·j/Mx) - 1)
        λ[0,0] = 1 to avoid division by zero (DC component zeroed after).
        """
        i = torch.arange(My, dtype=torch.float32)
        j = torch.arange(Mx, dtype=torch.float32)
        ev_y = 2.0 * (torch.cos(math.pi * i / My) - 1.0)  # (My,)
        ev_x = 2.0 * (torch.cos(math.pi * j / Mx) - 1.0)  # (Mx,)
        ev = ev_y.unsqueeze(1) + ev_x.unsqueeze(0)  # (My, Mx)
        ev[0, 0] = 1.0  # avoid div-by-zero for DC
        return ev

    @staticmethod
    def _dct2d(x: Tensor) -> Tensor:
        """2D DCT-II via FFT on mirrored input (Neumann BC)."""
        N, M = x.shape
        # Mirror along both axes to create even-symmetric extension
        x_mirror = torch.cat([x, x.flip(0)], dim=0)
        x_mirror = torch.cat([x_mirror, x_mirror.flip(1)], dim=1)
        X = torch.fft.rfft2(x_mirror)
        return X[:N, :M].real

    @staticmethod
    def _idct2d(X: Tensor, shape: tuple) -> Tensor:
        """2D inverse DCT-II via FFT on mirrored spectrum."""
        N, M = shape
        # Build mirrored spectrum for inverse FFT
        full_r = torch.zeros(2 * N, M + 1, dtype=X.dtype, device=X.device)
        full_r[:N, :M] = X
        full_r[N:, :M] = X.flip(0)
        x_mirror = torch.fft.irfft2(full_r, s=(2 * N, 2 * M))
        return x_mirror[:N, :M]

    @staticmethod
    def _bell(a: Tensor, w: float) -> Tensor:
        """Vectorised bell-shaped basis function ψ(a, w).

        ψ = 1 - 2a²/w²        if |a| ≤ w/2
        ψ = 2(|a| - w)²/w²    if w/2 < |a| ≤ w
        ψ = 0                  otherwise

        Parameters
        ----------
        a : Tensor
            Signed distance from component centre to bin centre (any shape).
        w : float
            Half-width of the component along this axis.
        """
        abs_a = a.abs()
        half_w = w / 2.0
        w2 = w * w

        # Region 1: |a| ≤ w/2
        region1 = 1.0 - 2.0 * a * a / w2

        # Region 2: w/2 < |a| ≤ w
        region2 = 2.0 * (abs_a - w).pow(2) / w2

        result = torch.where(abs_a <= half_w, region1,
                             torch.where(abs_a <= w, region2,
                                         torch.zeros_like(a)))
        return result

    # ------------------------------------------------------------------
    # Public configuration methods
    # ------------------------------------------------------------------

    def set_exclusion(self, x1_um: float, y1_um: float, x2_um: float, y2_um: float) -> None:
        """Set ρ_target = 0 for all bins overlapping the given rectangle (µm coords)."""
        bs = self.bin_size_um
        col_lo = max(0, int(x1_um / bs))
        col_hi = min(self.Mx, math.ceil(x2_um / bs))
        row_lo = max(0, int(y1_um / bs))
        row_hi = min(self.My, math.ceil(y2_um / bs))
        self.rho_target[row_lo:row_hi, col_lo:col_hi] = 0.0  # type: ignore[index]

    def add_soft_exclusions(
        self,
        exclusions: list[tuple[float, float, float]],
        scale: float = 0.3,
    ) -> None:
        """Reduce rho_target with Gaussian falloff around exclusion points.

        Parameters
        ----------
        exclusions : list of (x_um, y_um, radius_um)
            Centre and radius of each soft-exclusion region in microns.
        scale : float
            Minimum multiplier at the exclusion centre.  For example, 0.3
            reduces ρ_target to 30 % of its current value at the centre.
            Gaussian sigma = radius / 2.  Only bins within 2 * radius of the
            centre are affected.
        """
        bs = self.bin_size_um
        rho_target: Tensor = self.rho_target  # type: ignore[assignment]

        for x_um, y_um, radius_um in exclusions:
            sigma = radius_um / 2.0
            sigma2 = sigma * sigma

            # Bin index of exclusion centre (fractional)
            cx_bin = x_um / bs
            cy_bin = y_um / bs
            r_bins = radius_um / bs  # search radius in bins

            col_lo = max(0, int(math.floor(cx_bin - 2.0 * r_bins)))
            col_hi = min(self.Mx, int(math.ceil(cx_bin + 2.0 * r_bins)) + 1)
            row_lo = max(0, int(math.floor(cy_bin - 2.0 * r_bins)))
            row_hi = min(self.My, int(math.ceil(cy_bin + 2.0 * r_bins)) + 1)

            for row in range(row_lo, row_hi):
                for col in range(col_lo, col_hi):
                    # Bin centre position in µm
                    bx = (col + 0.5) * bs
                    by = (row + 0.5) * bs
                    dx = bx - x_um
                    dy = by - y_um
                    d2 = dx * dx + dy * dy
                    gaussian = math.exp(-0.5 * d2 / sigma2)
                    multiplier = 1.0 - (1.0 - scale) * gaussian
                    rho_target[row, col] = rho_target[row, col] * multiplier

    def modulate_target(self, congestion_map: Tensor) -> None:
        """Reduce ρ_target where routing congestion > 1.

        Parameters
        ----------
        congestion_map : Tensor, shape (My, Mx), float32
            Congestion ratio; values > 1 mean over-congested.
        """
        # Scale down target by 1/congestion where congestion > 1
        factor = torch.where(congestion_map > 1.0, 1.0 / congestion_map.clamp(min=1e-6),
                              torch.ones_like(congestion_map))
        self.rho_target = self.rho_target * factor  # type: ignore[assignment]

    # ------------------------------------------------------------------
    # Forward pass
    # ------------------------------------------------------------------

    def forward(self, positions: Tensor) -> Tensor:
        """Compute the ePlace density penalty.

        Parameters
        ----------
        positions : Tensor, shape (num_components, 2), float32
            Component centre positions in microns; must require_grad for
            gradients to flow back to the placer.

        Returns
        -------
        Tensor
            Scalar density penalty DN = Σᵢ qᵢ · φ(xᵢ, yᵢ).
        """
        num_comps = positions.shape[0]
        device = positions.device
        bs = self.bin_size_um

        # Bin centre coordinates  (My, Mx)
        bx = (torch.arange(self.Mx, device=device, dtype=torch.float32) + 0.5) * bs
        by = (torch.arange(self.My, device=device, dtype=torch.float32) + 0.5) * bs

        # Accumulate density grid  (My, Mx)
        rho = torch.zeros(self.My, self.Mx, device=device, dtype=torch.float32)

        for i in range(num_comps):
            cx = positions[i, 0]
            cy = positions[i, 1]
            wi = float(self.comp_widths_um[i])   # type: ignore[index]
            hi = float(self.comp_heights_um[i])  # type: ignore[index]

            # Bell width must be at least the bin pitch so the component
            # influences at least its nearest-neighbour bins.  This follows
            # the ePlace convention: effective width = max(real_width, bin_size).
            wi = max(wi, bs)
            hi = max(hi, bs)

            # Bell contributions along each axis
            # ax: (Mx,)  ay: (My,)
            ax = bx - cx
            ay = by - cy
            psi_x = self._bell(ax, wi)   # (Mx,)
            psi_y = self._bell(ay, hi)   # (My,)

            # Outer product → (My, Mx)
            rho = rho + torch.outer(psi_y, psi_x)

        # ---- Poisson solve ----
        # Excess density
        rho_target = self.rho_target.to(device=device)  # type: ignore[union-attr]
        excess = torch.clamp(rho - rho_target, min=0.0)

        # Overflow metric (scalar, detached — used for reporting only)
        total_rho = rho.detach().sum()
        overflow_val = float(excess.detach().sum() / total_rho.clamp(min=1e-12))
        self._last_overflow = overflow_val

        # DCT Poisson solve with Neumann boundary conditions.
        # Neumann BCs = zero gradient at board edges = no force pushes
        # components toward/through edges. Replaces the periodic-BC FFT
        # solve that created phantom edge forces.
        ev = self.eigenvalues.to(device=device)  # type: ignore[union-attr]
        excess_dct = self._dct2d(excess)
        phi_dct = -excess_dct / ev
        phi_dct[0, 0] = 0.0  # zero DC — no constant offset
        phi = self._idct2d(phi_dct, (self.My, self.Mx))

        # ---- Bilinear interpolation of φ at each component centre ----
        # Map positions to fractional bin indices, then bilinear interp.
        loss = torch.tensor(0.0, device=device, dtype=positions.dtype)

        for i in range(num_comps):
            cx = positions[i, 0].clamp(0, self.board_w_um)
            cy = positions[i, 1].clamp(0, self.board_h_um)
            qi = self.real_widths_um[i] * self.real_heights_um[i]  # type: ignore[index]

            # Fractional bin index (0-based, bin centre at +0.5)
            fx = cx / bs - 0.5
            fy = cy / bs - 0.5

            # Clamp to valid grid range
            fx = fx.clamp(0.0, float(self.Mx - 2))
            fy = fy.clamp(0.0, float(self.My - 2))

            x0 = fx.long()
            y0 = fy.long()
            x0 = x0.clamp(0, self.Mx - 2)
            y0 = y0.clamp(0, self.My - 2)
            x1 = (x0 + 1).clamp(max=self.Mx - 1)
            y1 = (y0 + 1).clamp(max=self.My - 1)

            wx1 = fx - x0.float()
            wy1 = fy - y0.float()
            wx0 = 1.0 - wx1
            wy0 = 1.0 - wy1

            phi_i = (wy0 * (wx0 * phi[y0, x0] + wx1 * phi[y0, x1])
                     + wy1 * (wx0 * phi[y1, x0] + wx1 * phi[y1, x1]))

            loss = loss + qi * phi_i

        self._last_value = float(loss.detach())
        return loss * self.weight

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------

    def report(self) -> dict:
        """Return a summary dict for logging / diagnostics."""
        return {
            "value": self._last_value,
            "overflow": self._last_overflow,
            "grid_shape": (self.My, self.Mx),
            "bin_size_um": self.bin_size_um,
            "weight": self.weight,
        }

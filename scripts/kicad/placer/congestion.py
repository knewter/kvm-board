"""RUDY (Rectangle-Uniform wire-DensitY) congestion estimator.

Non-differentiable. Computes per-bin routing demand from net bounding boxes
and compares it against available routing supply.

For each net, RUDY assumes wire density is distributed uniformly over the
net's bounding box rectangle.  The demand contributed by net i to a bin is:

    demand_ij = 1 / (bbox_w_i * bbox_h_i)  if bin j is inside the bbox
                0                           otherwise

Supply per bin = (bin_size_um * num_routing_layers * 2) / track_pitch_um

Reference: Huang et al., "Routability-Driven Placement and White Space
Allocation" (IEEE TCAD 2011).

All positions are in **microns** (consistent with WirelengthLSE /
DensityFieldPenalty).  bin_size is given in **mm** and converted to µm.
"""
from __future__ import annotations

import math

import torch
from torch import Tensor


class RUDYEstimator:
    """RUDY per-bin routing demand estimator.

    Parameters
    ----------
    board_w_um : float
        Board width in microns.
    board_h_um : float
        Board height in microns.
    bin_size_mm : float
        Size of each demand bin in mm (converted to µm internally).
    num_routing_layers : int
        Number of routing layers (default 2 for a 4-layer board where 2
        layers carry signals).
    track_pitch_um : float
        Centre-to-centre track pitch in microns (default 350 µm).
    """

    def __init__(
        self,
        board_w_um: float,
        board_h_um: float,
        bin_size_mm: float,
        num_routing_layers: int = 2,
        track_pitch_um: float = 350.0,
    ) -> None:
        self.board_w_um = float(board_w_um)
        self.board_h_um = float(board_h_um)

        bin_size_um = bin_size_mm * 1_000.0
        self.bin_size_um = bin_size_um

        self.num_bins_x = math.ceil(board_w_um / bin_size_um)
        self.num_bins_y = math.ceil(board_h_um / bin_size_um)

        # Supply: how many tracks fit through one bin edge in each direction
        # multiplied by 2 (H + V capacity) and the number of routing layers.
        # supply = (bin_size_um / track_pitch_um) * num_routing_layers * 2
        self.supply_per_bin: float = (
            bin_size_um * num_routing_layers * 2.0
        ) / track_pitch_um

    # ------------------------------------------------------------------
    # Core methods
    # ------------------------------------------------------------------

    def compute_demand(self, net_bboxes: Tensor) -> Tensor:
        """Compute the RUDY demand map.

        Parameters
        ----------
        net_bboxes : Tensor, shape (num_nets, 4), float32
            Per-net bounding boxes [x_min, y_min, x_max, y_max] in microns.

        Returns
        -------
        Tensor, shape (num_bins_y, num_bins_x), float32
            Routing demand accumulated over all nets.
        """
        if net_bboxes.numel() == 0 or net_bboxes.shape[0] == 0:
            return torch.zeros(self.num_bins_y, self.num_bins_x, dtype=torch.float32)

        num_nets = net_bboxes.shape[0]
        bs = self.bin_size_um

        # Bin centre coordinates
        # bx: (num_bins_x,)  by: (num_bins_y,)
        device = net_bboxes.device
        bx = (torch.arange(self.num_bins_x, device=device, dtype=torch.float32) + 0.5) * bs
        by = (torch.arange(self.num_bins_y, device=device, dtype=torch.float32) + 0.5) * bs

        demand = torch.zeros(self.num_bins_y, self.num_bins_x, device=device, dtype=torch.float32)

        x_min = net_bboxes[:, 0]   # (num_nets,)
        y_min = net_bboxes[:, 1]
        x_max = net_bboxes[:, 2]
        y_max = net_bboxes[:, 3]

        bbox_w = (x_max - x_min).clamp(min=1.0)   # avoid divide-by-zero
        bbox_h = (y_max - y_min).clamp(min=1.0)
        density = 1.0 / (bbox_w * bbox_h)  # (num_nets,)

        for n in range(num_nets):
            d = float(density[n])

            # Find bin range that overlaps this net's bounding box
            col_lo = max(0, int(math.floor(float(x_min[n]) / bs)))
            col_hi = min(self.num_bins_x, int(math.ceil(float(x_max[n]) / bs)))
            row_lo = max(0, int(math.floor(float(y_min[n]) / bs)))
            row_hi = min(self.num_bins_y, int(math.ceil(float(y_max[n]) / bs)))

            if col_hi > col_lo and row_hi > row_lo:
                demand[row_lo:row_hi, col_lo:col_hi] += d

        return demand

    def set_zone_supply_mask(
        self,
        zone_pads: list[dict],
        zone_clearance_factor: float = 2.0,
    ) -> None:
        """Precompute per-bin supply reduction from zone-connected pads.

        Zone copper fills between pads, reducing routing channels.
        Computed once at init — zone pads are on fixed components and don't move.

        Parameters
        ----------
        zone_pads : list of dict
            Each dict: {'x_um': float, 'y_um': float, 'radius_um': float}
            (pad center + effective radius including clearance halo)
        zone_clearance_factor : float
            Each mm^2 of zone pad blocks this many mm^2 of routing space (default 2.0).
        """
        mask = torch.ones(self.num_bins_y, self.num_bins_x, dtype=torch.float32)
        bs = self.bin_size_um
        bin_area = bs * bs  # µm²

        for pad in zone_pads:
            cx = float(pad["x_um"])
            cy = float(pad["y_um"])
            r = float(pad["radius_um"])

            # Bounding box of the clearance circle — find overlapping bins
            col_lo = max(0, int(math.floor((cx - r) / bs)))
            col_hi = min(self.num_bins_x, int(math.ceil((cx + r) / bs)))
            row_lo = max(0, int(math.floor((cy - r) / bs)))
            row_hi = min(self.num_bins_y, int(math.ceil((cy + r) / bs)))

            r_sq = r * r
            for row in range(row_lo, row_hi):
                for col in range(col_lo, col_hi):
                    # Bin centre
                    bx_c = (col + 0.5) * bs
                    by_c = (row + 0.5) * bs

                    # Approximate overlap: clamp the circle's bbox onto this bin
                    # and compute the fraction of the bin covered.
                    # Use a conservative circular cap approximation:
                    # overlap_area ≈ π * min(r, bin_half)² clamped to bin_area.
                    dx = max(0.0, abs(bx_c - cx) - bs * 0.5)
                    dy = max(0.0, abs(by_c - cy) - bs * 0.5)
                    dist_sq = dx * dx + dy * dy

                    if dist_sq >= r_sq:
                        # Circle does not reach this bin
                        continue

                    # Overlap fraction: ratio of blocked area to bin area,
                    # scaled by zone_clearance_factor.
                    # Approximate blocked area as min(circle area, bin area).
                    circle_area = math.pi * r_sq
                    overlap_fraction = min(circle_area, bin_area) / bin_area
                    reduction = overlap_fraction * zone_clearance_factor

                    mask[row, col] -= reduction

        # Clamp supply mask to [0.1, 1.0]
        self.zone_supply_mask = mask.clamp(min=0.1, max=1.0)

    def congestion_ratio(self, demand: Tensor) -> Tensor:
        """Compute congestion ratio (demand / supply) per bin.

        Parameters
        ----------
        demand : Tensor, shape (num_bins_y, num_bins_x), float32
            Output of :meth:`compute_demand`.

        Returns
        -------
        Tensor, shape (num_bins_y, num_bins_x), float32
            Values > 1.0 indicate over-congested bins.
        """
        effective_supply = self.supply_per_bin
        if hasattr(self, "zone_supply_mask"):
            # zone_supply_mask is built on CPU at init; cache it on whichever
            # device `demand` lives on so the placer's per-iteration congestion
            # call doesn't pay a device transfer cost AND doesn't crash with
            # a cuda↔cpu tensor mismatch when the placer runs on GPU.
            cache = getattr(self, "_zone_mask_device_cache", (None, None))
            cached_dev, cached_mask = cache
            if cached_dev != demand.device:
                cached_mask = self.zone_supply_mask.to(demand.device)
                self._zone_mask_device_cache = (demand.device, cached_mask)
            effective_supply = self.supply_per_bin * cached_mask
        return demand / effective_supply

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------

    def report(self, demand: Tensor) -> dict:
        """Return a summary dict for logging.

        Parameters
        ----------
        demand : Tensor
            Output of :meth:`compute_demand`.
        """
        ratio = self.congestion_ratio(demand)
        return {
            "max_congestion": float(ratio.max()),
            "mean_congestion": float(ratio.mean()),
            "congested_bins": int((ratio > 1.0).sum()),
            "total_bins": ratio.numel(),
            "supply_per_bin": self.supply_per_bin,
            "grid_shape": (self.num_bins_y, self.num_bins_x),
        }

"""Net crossing penalty for PCB placement.

Ported from Cypress (ISPD 2025, NVIDIA): computes a differentiable
penalty for nets whose source-sink segments cross. Uses a bell function
to smooth the crossing indicator so gradients flow cleanly.

Reference: dreamplace/ops/net_crossing/src/net_crossing.cpp
"""

import torch
from torch import nn, Tensor


def _bell(x: Tensor, lam: float = 2.0, mu: float = 2.0, sigma: float = 1.0) -> Tensor:
    """Smooth bell function: 1.0 at center, 0.0 outside [-0.5, 0.5].

    bell(x) = 1 - λx²           if |x| ≤ 0.5
            = μ(σ - |x|)²       if 0.5 < |x| ≤ 1
            = 0                  otherwise
    """
    abs_x = x.abs()
    result = torch.zeros_like(x)
    inner = abs_x <= 0.5
    outer = (abs_x > 0.5) & (abs_x <= 1.0)
    result[inner] = 1.0 - lam * x[inner] ** 2
    result[outer] = mu * (sigma - abs_x[outer]) ** 2
    return result


class NetCrossing(nn.Module):
    """Differentiable net crossing penalty.

    Decomposes nets into source-sink pin pairs, computes smooth crossing
    indicators for all segment pairs from different nets, returns total
    crossing loss.

    Parameters
    ----------
    pin_comp_idx : Tensor (num_nets, max_pins) int64
        Component index for each pin.
    pin_offset_x, pin_offset_y : Tensor (num_nets, max_pins) float32
        Pin offsets from component center, in microns.
    net_mask : Tensor (num_nets, max_pins) bool
        Which entries are valid pins.
    """

    def __init__(self, pin_comp_idx: Tensor, pin_offset_x: Tensor,
                 pin_offset_y: Tensor, net_mask: Tensor):
        super().__init__()
        self.register_buffer("pin_comp_idx", pin_comp_idx)
        self.register_buffer("pin_offset_x", pin_offset_x)
        self.register_buffer("pin_offset_y", pin_offset_y)
        self.register_buffer("net_mask", net_mask)

        # Pre-compute source-sink segment pairs across all nets.
        # Each net's source is pin 0, sinks are pins 1..N.
        # We store (net_idx, src_pin_col, sink_pin_col) for each segment.
        segments = []  # (net_idx, src_col, sink_col)
        num_nets = net_mask.shape[0]
        for i in range(num_nets):
            valid_cols = net_mask[i].nonzero(as_tuple=True)[0]
            if len(valid_cols) < 2:
                continue
            src_col = valid_cols[0].item()
            for sink_col in valid_cols[1:]:
                segments.append((i, src_col, sink_col.item()))

        self._num_segments = len(segments)
        if segments:
            seg_t = torch.tensor(segments, dtype=torch.int64)
            self.register_buffer("_seg_net", seg_t[:, 0])
            self.register_buffer("_seg_src_col", seg_t[:, 1])
            self.register_buffer("_seg_sink_col", seg_t[:, 2])
        else:
            self.register_buffer("_seg_net", torch.zeros(0, dtype=torch.int64))
            self.register_buffer("_seg_src_col", torch.zeros(0, dtype=torch.int64))
            self.register_buffer("_seg_sink_col", torch.zeros(0, dtype=torch.int64))

        print(f"  Net crossings: {self._num_segments} source-sink segments from {num_nets} nets")

    def forward(self, positions: Tensor) -> Tensor:
        """Compute total crossing loss.

        Parameters
        ----------
        positions : Tensor (num_comps, 2) float32
            Current component positions in microns.

        Returns
        -------
        Tensor scalar — total crossing penalty (differentiable).
        """
        if self._num_segments < 2:
            # Return a zero that's part of the graph (sum of positions * 0)
            return (positions * 0).sum()

        # Compute pin positions for each segment endpoint
        seg_net = self._seg_net
        seg_src = self._seg_src_col
        seg_sink = self._seg_sink_col

        src_comp = self.pin_comp_idx[seg_net, seg_src]   # (S,)
        sink_comp = self.pin_comp_idx[seg_net, seg_sink]  # (S,)

        x1 = positions[src_comp, 0] + self.pin_offset_x[seg_net, seg_src]
        y1 = positions[src_comp, 1] + self.pin_offset_y[seg_net, seg_src]
        x2 = positions[sink_comp, 0] + self.pin_offset_x[seg_net, seg_sink]
        y2 = positions[sink_comp, 1] + self.pin_offset_y[seg_net, seg_sink]

        # Vectorized pairwise crossing computation.
        # For S segments, compute S*(S-1)/2 pairs.
        S = self._num_segments

        dx_i = x2 - x1  # (S,)
        dy_i = y2 - y1

        # For efficiency on 300 segments, use a loop over chunks
        # rather than a full S×S matrix (which would be 90K entries — fine for CPU)
        total = torch.tensor(0.0, device=positions.device)

        for i in range(S):
            # Skip same-net pairs
            mask = seg_net[i + 1:] != seg_net[i]
            if not mask.any():
                continue
            j_idx = torch.arange(i + 1, S, device=positions.device)[mask]

            denom = dx_i[i] * dy_i[j_idx] - dy_i[i] * dx_i[j_idx]
            # Avoid division by zero (parallel segments)
            safe_denom = denom.clamp(min=1e-12)

            dx_ij = x1[i] - x1[j_idx]
            dy_ij = y1[i] - y1[j_idx]

            t = (dx_ij * dy_i[j_idx] - dy_ij * dx_i[j_idx]) / safe_denom
            u = -(dx_i[i] * dy_ij - dy_i[i] * dx_ij) / safe_denom

            crossing = _bell(t - 0.5) * _bell(u - 0.5)
            total = total + crossing.sum()

        return total

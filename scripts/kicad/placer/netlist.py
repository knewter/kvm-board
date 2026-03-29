"""Netlist extraction and HPWL scoring for routing-aware placement.

Reads connectivity from a live KiCad board via kipy and provides
scoring functions that minimize total wirelength.
"""
from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class NetInfo:
    """A net and the component refs + pad positions on it."""
    name: str
    pads: list[tuple[str, float, float]] = field(default_factory=list)
    # (ref, board_x, board_y) for each pad on this net


class Netlist:
    """Connectivity extracted from a KiCad board.

    Provides HPWL scoring: given a candidate placement for a component,
    estimate the wirelength impact on all connected nets.
    """

    POWER_NETS = frozenset({'GND', '+3V3', '+1V2', '+1V8', '+2V5', '+5V', 'HDMI_5V'})

    def __init__(self):
        self.nets: dict[str, NetInfo] = {}          # net_name → NetInfo
        self.ref_nets: dict[str, set[str]] = defaultdict(set)  # ref → net names
        self.ref_positions: dict[str, tuple[float, float]] = {}  # ref → (cx, cy)

    @classmethod
    def from_board(cls, board, cfg) -> "Netlist":
        """Extract netlist from a live KiCad board via kipy."""
        nl = cls()

        fps = board.get_footprints()
        fp_bbs = {}
        for fp in fps:
            ref = fp.reference_field.text.value if fp.reference_field else ''
            if not ref:
                continue
            bb = board.get_item_bounding_box(fp)
            # Tolerance for pad matching
            tol = 0.5e6
            fp_bbs[ref] = (bb.pos.x - tol, bb.pos.y - tol,
                           bb.pos.x + bb.size.x + tol, bb.pos.y + bb.size.y + tol)
            # Store center position (board-relative)
            nl.ref_positions[ref] = (
                fp.position.x / 1e6 - cfg.origin_x,
                fp.position.y / 1e6 - cfg.origin_y,
            )

        for pad in board.get_pads():
            net_name = pad.net.name if hasattr(pad, 'net') and pad.net else ''
            if not net_name or net_name.startswith('unconnected'):
                continue

            px, py = pad.position.x, pad.position.y
            board_x = px / 1e6 - cfg.origin_x
            board_y = py / 1e6 - cfg.origin_y

            # Find owning footprint
            for ref, (x1, y1, x2, y2) in fp_bbs.items():
                if x1 <= px <= x2 and y1 <= py <= y2:
                    nl.ref_nets[ref].add(net_name)
                    if net_name not in nl.nets:
                        nl.nets[net_name] = NetInfo(name=net_name)
                    nl.nets[net_name].pads.append((ref, board_x, board_y))
                    break

        return nl

    def connected_refs(self, ref: str) -> set[str]:
        """Return all refs that share a net with ref."""
        connected = set()
        for net_name in self.ref_nets.get(ref, set()):
            net = self.nets.get(net_name)
            if net:
                for pad_ref, _, _ in net.pads:
                    if pad_ref != ref:
                        connected.add(pad_ref)
        return connected

    def hpwl_for_ref(
        self,
        ref: str,
        candidate_pos: tuple[float, float],
        placed_positions: dict[str, tuple[float, float]],
    ) -> float:
        """Compute total HPWL contribution for placing ref at candidate_pos.

        For each net that ref connects to:
        - Find all other placed components on that net
        - Compute the half-perimeter wirelength (HPWL) of the net's
          bounding box, using candidate_pos for ref's pads
        - Sum across all nets

        Lower is better. Returns 0 if ref has no connections.
        """
        total_hpwl = 0.0
        cx, cy = candidate_pos

        for net_name in self.ref_nets.get(ref, set()):
            net = self.nets.get(net_name)
            if not net:
                continue

            # Skip power nets — they connect via planes, not traces
            if net_name in self.POWER_NETS:
                continue

            # Collect positions of all placed pads on this net
            xs = []
            ys = []
            for pad_ref, pad_x, pad_y in net.pads:
                if pad_ref == ref:
                    # Use candidate position instead of current position
                    xs.append(cx)
                    ys.append(cy)
                elif pad_ref in placed_positions:
                    px, py = placed_positions[pad_ref]
                    xs.append(px)
                    ys.append(py)
                # Skip unplaced refs — they don't contribute to HPWL yet

            if len(xs) >= 2:
                # HPWL = (max_x - min_x) + (max_y - min_y)
                total_hpwl += (max(xs) - min(xs)) + (max(ys) - min(ys))

        return total_hpwl

    def hpwl_for_group(
        self,
        refs: list[str],
        candidate_center: tuple[float, float],
        placed_positions: dict[str, tuple[float, float]],
    ) -> float:
        """Compute total HPWL for placing a group at candidate_center.

        Uses the group center as the position for all refs in the group
        (approximation — individual positions within the group aren't known yet).
        """
        total = 0.0
        for ref in refs:
            total += self.hpwl_for_ref(ref, candidate_center, placed_positions)
        return total

    def build_tensors(self, ref_order: list[str], device=None) -> dict:
        """Build PyTorch index tensors for vectorized HPWL computation.

        Args:
            ref_order: ordered list of component refs. Index i corresponds to row i
                       in the position tensor.
            device: torch device ('cpu' or 'cuda')

        Returns:
            dict with:
                pin_comp_idx: (num_nets, max_pins) int64 — component index per pin
                pin_offset_x: (num_nets, max_pins) float32 — pad x offset from comp center (mm)
                pin_offset_y: (num_nets, max_pins) float32 — pad y offset from comp center (mm)
                net_mask:     (num_nets, max_pins) bool — which entries are valid
                net_names:    list[str] — net name per row
        """
        import torch

        ref_to_idx: dict[str, int] = {ref: i for i, ref in enumerate(ref_order)}

        # Filter nets: exclude power nets and nets with < 2 pins in ref_order
        filtered_nets: list[tuple[str, list[tuple[str, float, float]]]] = []
        for net_name, net_info in self.nets.items():
            if net_name in self.POWER_NETS:
                continue
            # Only keep pads whose ref is in ref_order
            valid_pads = [
                (ref, px, py)
                for ref, px, py in net_info.pads
                if ref in ref_to_idx
            ]
            if len(valid_pads) < 2:
                continue
            filtered_nets.append((net_name, valid_pads))

        num_nets = len(filtered_nets)
        if num_nets == 0:
            # Return empty tensors with consistent shapes
            empty = torch.zeros((0, 0), device=device)
            return {
                'pin_comp_idx': empty.long(),
                'pin_offset_x': empty.float(),
                'pin_offset_y': empty.float(),
                'net_mask': empty.bool(),
                'net_names': [],
            }

        max_pins = max(len(pads) for _, pads in filtered_nets)

        # Allocate tensors
        pin_comp_idx = torch.zeros((num_nets, max_pins), dtype=torch.int64, device=device)
        pin_offset_x = torch.zeros((num_nets, max_pins), dtype=torch.float32, device=device)
        pin_offset_y = torch.zeros((num_nets, max_pins), dtype=torch.float32, device=device)
        net_mask = torch.zeros((num_nets, max_pins), dtype=torch.bool, device=device)
        net_names: list[str] = []

        for row, (net_name, pads) in enumerate(filtered_nets):
            net_names.append(net_name)
            for col, (ref, pad_x, pad_y) in enumerate(pads):
                comp_idx = ref_to_idx[ref]
                cx, cy = self.ref_positions.get(ref, (0.0, 0.0))
                pin_comp_idx[row, col] = comp_idx
                pin_offset_x[row, col] = pad_x - cx
                pin_offset_y[row, col] = pad_y - cy
                net_mask[row, col] = True

        return {
            'pin_comp_idx': pin_comp_idx,
            'pin_offset_x': pin_offset_x,
            'pin_offset_y': pin_offset_y,
            'net_mask': net_mask,
            'net_names': net_names,
        }

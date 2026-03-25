"""Geometry-aware edge connector placement.

Edge connectors sit at a board edge with their mating face accessible for
cable plugging. This module computes the correct position and rotation for
a connector given its footprint geometry and the desired placement mode.

Coordinate system follows KiCad conventions:
  - Origin (0, 0) is the top-left corner of the board
  - X increases rightward
  - Y increases downward
  - Rotation in degrees, counter-clockwise positive

Sides and their rotations:
  - top:    rotation=180 (connector faces upward / outward)
  - bottom: rotation=0   (connector faces downward / outward)
  - left:   rotation=90  (connector faces leftward / outward)
  - right:  rotation=270 (connector faces rightward / outward)
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class EdgePosition:
    """Computed placement position for an edge connector."""
    x: float        # mm, in board coordinate space
    y: float        # mm, in board coordinate space
    rotation: float  # degrees


@dataclass
class FootprintInfo:
    """Geometry of a connector footprint relative to its center point.

    All offsets are in the footprint's local coordinate space (before rotation).
    Negative Y values are above center (closer to the top edge when unrotated).
    """
    pad_min_y: float    # closest pad Y offset from center (negative = above center)
    pad_max_y: float    # farthest pad Y offset from center
    bbox_min_y: float   # bounding box top edge offset (negative = above center)
    bbox_max_y: float   # bounding box bottom edge offset
    pcb_edge_y: float | None = None  # PCB Edge marker offset from center, if present


# Minimum distance a pad must be inside the board edge (mm)
_PAD_SAFETY_MARGIN = 0.2


def compute_edge_position(
    side: str,
    align: str,
    fp_info: FootprintInfo,
    board_width: float,
    board_height: float,
) -> EdgePosition:
    """Compute placement position for an edge connector.

    Args:
        side:         One of "top", "bottom", "left", "right".
        align:        One of "pcb_edge_marker", "flush", "inset".
                      - "pcb_edge_marker": use PCB Edge courtyard marker to
                        align connector mating face exactly at the board edge.
                      - "flush": bounding box edge is flush with board edge
                        (connector body fully on board, may overhang).
                      - "inset": pads sit 0.3mm inside board edge (default).
        fp_info:      Footprint geometry description.
        board_width:  Board width in mm.
        board_height: Board height in mm.

    Returns:
        EdgePosition with x, y (in board space) and rotation in degrees.
    """
    if side == "top":
        return _place_top(align, fp_info, board_width)
    elif side == "bottom":
        return _place_bottom(align, fp_info, board_width, board_height)
    elif side == "left":
        return _place_left(align, fp_info, board_height)
    elif side == "right":
        return _place_right(align, fp_info, board_width, board_height)
    else:
        raise ValueError(f"Unknown side: {side!r}. Must be top/bottom/left/right.")


# ---------------------------------------------------------------------------
# Side-specific placement helpers
# ---------------------------------------------------------------------------

def _place_top(align: str, fp: FootprintInfo, board_width: float) -> EdgePosition:
    """Place on top edge. Rotation=180, connector faces upward.

    At 180° rotation the footprint is flipped: local +Y maps to board -Y
    (upward), so pad_min_y (negative in local space) becomes the highest point
    on the board (smallest board Y). We want those pads near board Y=0.

    The relationship between board Y of a pad and footprint center Y is:
        board_pad_y = center_y + pad_offset_y   (after 180° flip offsets invert
                                                  but we model them pre-rotation)

    For 180° rotation, KiCad mirrors the footprint so:
        board_pad_y = center_y - pad_local_y

    However the spec states the simpler model:
        "at 180° rotation, footprint offset maps directly"
        y = fp_info.pcb_edge_y  → places PCB edge marker at y=0

    We follow the spec's direct model throughout.
    """
    rotation = 180.0
    x = board_width / 2.0

    if align == "pcb_edge_marker" and fp.pcb_edge_y is not None:
        # PCB Edge marker mode: place center so marker lands exactly at board
        # edge (y=0). No safety clamp — the marker is designed for overhang.
        y = fp.pcb_edge_y
        return EdgePosition(x=x, y=y, rotation=rotation)
    elif align == "flush":
        # Bounding box top (bbox_min_y, negative) should sit at board edge y=0
        # center_y + bbox_min_y = 0  →  center_y = -bbox_min_y
        y = -fp.bbox_min_y + 0.5
    else:
        # inset: pads 0.3mm inside top edge
        # center_y + pad_min_y = 0.3  →  center_y = 0.3 - pad_min_y
        y = -fp.pad_min_y + 0.3

    # Safety: ensure pad_min_y (the pad closest to edge) is >= 0.2mm inside board.
    # Use a small epsilon to avoid floating-point precision issues at the boundary.
    if y + fp.pad_min_y < _PAD_SAFETY_MARGIN - 1e-9:
        y = _PAD_SAFETY_MARGIN - fp.pad_min_y

    return EdgePosition(x=x, y=y, rotation=rotation)


def _place_bottom(
    align: str, fp: FootprintInfo, board_width: float, board_height: float
) -> EdgePosition:
    """Place on bottom edge. Rotation=0, connector faces downward.

    At 0° rotation, pad_max_y (the farthest pad below center) is the pad
    closest to the bottom board edge (y = board_height).

        board_pad_y = center_y + pad_max_y

    We want that near board_height.
    """
    rotation = 0.0
    x = board_width / 2.0

    if align == "pcb_edge_marker" and fp.pcb_edge_y is not None:
        # PCB edge marker should land at board_height. No safety clamp —
        # the marker is designed for intentional overhang.
        y = board_height - fp.pcb_edge_y
        return EdgePosition(x=x, y=y, rotation=rotation)
    elif align == "flush":
        # bbox_max_y (positive) at board_height; add 0.5mm margin
        y = board_height - fp.bbox_max_y - 0.5
    else:
        # inset: pads 0.3mm inside bottom edge
        y = board_height - fp.pad_max_y - 0.3

    # Safety: ensure pad_max_y is inside board
    if y + fp.pad_max_y > board_height - _PAD_SAFETY_MARGIN + 1e-9:
        y = board_height - _PAD_SAFETY_MARGIN - fp.pad_max_y

    return EdgePosition(x=x, y=y, rotation=rotation)


def _place_left(align: str, fp: FootprintInfo, board_height: float) -> EdgePosition:
    """Place on left edge. Rotation=90, connector faces leftward.

    At 90° rotation the footprint's Y axis maps to the board's X axis.
    pad_min_y (negative, closest to edge) maps to small board X values.

        board_pad_x = center_x + pad_min_y  (after 90° rotation)
    """
    rotation = 90.0
    y = board_height / 2.0

    if align == "pcb_edge_marker" and fp.pcb_edge_y is not None:
        x = fp.pcb_edge_y
        return EdgePosition(x=x, y=y, rotation=rotation)
    elif align == "flush":
        x = -fp.bbox_min_y + 0.5
    else:
        x = -fp.pad_min_y + 0.3

    # Safety: ensure pad_min_y (→ board X) is inside left edge (x=0)
    if x + fp.pad_min_y < _PAD_SAFETY_MARGIN - 1e-9:
        x = _PAD_SAFETY_MARGIN - fp.pad_min_y

    return EdgePosition(x=x, y=y, rotation=rotation)


def _place_right(
    align: str, fp: FootprintInfo, board_width: float, board_height: float
) -> EdgePosition:
    """Place on right edge. Rotation=270, connector faces rightward.

    At 270° rotation the footprint's Y axis maps to the board's -X axis.
    pad_max_y (positive, farthest from center) maps to large board X values.

        board_pad_x = center_x + pad_max_y
    """
    rotation = 270.0
    y = board_height / 2.0

    if align == "pcb_edge_marker" and fp.pcb_edge_y is not None:
        x = board_width - fp.pcb_edge_y
        return EdgePosition(x=x, y=y, rotation=rotation)
    elif align == "flush":
        x = board_width - fp.bbox_max_y - 0.5
    else:
        x = board_width - fp.pad_max_y - 0.3

    # Safety: ensure pad_max_y (→ board X) is inside right edge (x=board_width)
    if x + fp.pad_max_y > board_width - _PAD_SAFETY_MARGIN + 1e-9:
        x = board_width - _PAD_SAFETY_MARGIN - fp.pad_max_y

    return EdgePosition(x=x, y=y, rotation=rotation)

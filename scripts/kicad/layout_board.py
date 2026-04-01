#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["kicad-python", "torch"]
# ///
"""Declarative PCB layout orchestrator for the KVM carrier board.

Edits the .kicad_pcb file directly (no KiCad GUI needed) and executes the
full placement pipeline in three phases:

  Phase 0:  Board outline + PlacementState init + geometry scan
  Phase 1a: Module header placement (anchored to board edges)
  Phase 1b: Edge connector placement (anchored to board edges)
  Phase 1c: Near-constraint placement (topologically sorted)
  Phase 2:  Group placement (free-place via feasible region)
  Phase 3:  Legalization (iterative overlap resolver)
  Phase 4:  Label placement
  Phase 5:  Copper zone creation
  Phase 6:  Silkscreen (cartouche + labels + back text)
  Phase 7:  Verification

No running KiCad instance needed. Edits the .kicad_pcb file directly.

Usage:
    uv run scripts/kicad/layout_board.py
"""

import os
import sys

# Ensure the scripts/kicad directory is on sys.path for local imports.
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)

from pcb_editor import PCBEditor

# Compatibility shims for kipy types used throughout layout_board
def from_mm(val):
    """Convert mm to nanometers (KiCad internal unit)."""
    return int(val * 1e6)


class Vector2:
    """Minimal shim for kipy's Vector2."""
    def __init__(self, x=0, y=0):
        self.x = x
        self.y = y

    @classmethod
    def from_xy_mm(cls, x_mm, y_mm):
        return cls(int(x_mm * 1e6), int(y_mm * 1e6))

    @property
    def x_mm(self):
        return self.x / 1e6

    @property
    def y_mm(self):
        return self.y / 1e6


class Angle:
    """Minimal shim for kipy's Angle."""
    def __init__(self, degrees=0):
        self._deg = degrees

    @classmethod
    def from_degrees(cls, deg):
        return cls(deg)

    @property
    def degrees(self):
        return self._deg


class BoardLayer:
    """Minimal shim for kipy's BoardLayer."""
    @staticmethod
    def Value(name):
        return name

from board_config import BoardConfig
from gen_schematics import kvm_constraints
from placer.edge import FootprintInfo
from placer.groups import place_group
from placer.near import place_near
from placer.occupied import PlacementState, get_component_height
from placer.regions import resolve_exclusions
from placer.silkscreen import compute_cartouche, compute_labels, compute_back_silkscreen
from placer.verify import verify_placement


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def place_footprint(board, fp, x, y, angle, cfg):
    """Move a footprint to board-relative (x, y) with rotation."""
    fp.position = Vector2.from_xy_mm(cfg.origin_x + x, cfg.origin_y + y)
    fp.orientation = Angle.from_degrees(angle)
    board.update_items([fp])


def build_fp_lookup(board):
    """Build a dict mapping reference designator -> footprint object."""
    lookup = {}
    for fp in board.get_footprints():
        ref_field = fp.reference_field
        if ref_field:
            ref = ref_field.text.value
            lookup[ref] = fp
    return lookup


def get_fp_size_mm(board, fp):
    """Return (width_mm, height_mm) of a footprint's bounding box."""
    bb = board.get_item_bounding_box(fp)
    return (bb.size.x / 1e6, bb.size.y / 1e6)


def get_fp_origin_offset(board, fp):
    """Return (dx, dy) offset from footprint origin to bounding box center.

    When place_footprint positions a footprint at (x, y), the actual BB center
    ends up at (x + dx, y + dy). This matters for asymmetric footprints like
    connectors where the origin is at pad 1, not the geometric center.
    """
    bb = board.get_item_bounding_box(fp)
    fp_x = fp.position.x / 1e6
    fp_y = fp.position.y / 1e6
    bb_cx = bb.pos.x / 1e6 + bb.size.x / 2e6
    bb_cy = bb.pos.y / 1e6 + bb.size.y / 2e6
    return (bb_cx - fp_x, bb_cy - fp_y)


def get_ref_label_rect(board, fp, cfg):
    """Return board-relative (x, y, w, h) of a footprint's reference label, or None."""
    rf = fp.reference_field
    if not rf or not rf.text:
        return None
    try:
        rbb = board.get_item_bounding_box(rf.text)
        x = rbb.pos.x / 1e6 - cfg.origin_x
        y = rbb.pos.y / 1e6 - cfg.origin_y
        w = rbb.size.x / 1e6
        h = rbb.size.y / 1e6
        return (x, y, w, h)
    except Exception:
        return None


def register_in_state(state, board, fp, ref, cx, cy, fp_sizes, cfg, fixed=False):
    """Register a placed component's body as an occupied rect.

    Re-reads the bounding box from KiCad AFTER placement to get the true
    extent (includes courtyard, reference labels, etc.).
    Warns if the component extends past board bounds — never silently clamps.
    """
    # Re-read actual bounding box at current position — uses KiCad's
    # computed extent which includes courtyard, labels, body overhang
    bb = board.get_item_bounding_box(fp)
    w = bb.size.x / 1e6
    h = bb.size.y / 1e6
    x1 = bb.pos.x / 1e6 - cfg.origin_x
    y1 = bb.pos.y / 1e6 - cfg.origin_y
    # Update fp_sizes cache with actual values
    fp_sizes[ref] = (w, h)

    # Check for board edge violations — warn but still register
    if x1 < -0.1 or y1 < -0.1 or x1 + w > cfg.width + 0.1 or y1 + h > cfg.height + 0.1:
        overhangs = []
        if x1 < -0.1: overhangs.append(f"left by {-x1:.1f}mm")
        if y1 < -0.1: overhangs.append(f"top by {-y1:.1f}mm")
        if x1 + w > cfg.width + 0.1: overhangs.append(f"right by {x1+w-cfg.width:.1f}mm")
        if y1 + h > cfg.height + 0.1: overhangs.append(f"bottom by {y1+h-cfg.height:.1f}mm")
        print(f"  WARNING: {ref} extends past board edge: {', '.join(overhangs)}")

    # Register the FULL rect (not clamped) so collision detection sees the real extent
    state.place(ref, x1, y1, w, h, fixed=fixed)


def register_label_in_state(state, board, fp, ref, cfg):
    """Register a footprint's reference label as a collision rect in state."""
    label_rect = get_ref_label_rect(board, fp, cfg)
    if label_rect:
        lx, ly, lw, lh = label_rect
        comp_rect = state.get(ref)
        if comp_rect:
            ccx = comp_rect.x + comp_rect.w / 2
            ccy = comp_rect.y + comp_rect.h / 2
            lcx = lx + lw / 2
            lcy = ly + lh / 2
            state.place_label(ref, dx=lcx - ccx, dy=lcy - ccy, w=lw, h=lh)


def get_fp_center_mm(fp, cfg):
    """Return the board-relative (x, y) center of a footprint in mm."""
    return (fp.position.x / 1e6 - cfg.origin_x, fp.position.y / 1e6 - cfg.origin_y)


def get_footprint_info(board, fp, cfg, pads_by_ref, pcb_edge_offset=None):
    """Extract FootprintInfo for edge placement from a live footprint.

    Measures pad and body extents relative to the footprint center at its
    CURRENT position and orientation. Caller must ensure the footprint is
    already rotated to its intended edge orientation before calling.

    Parameters
    ----------
    pcb_edge_offset:
        Y offset from footprint origin to the PCB Edge marker (mm).
        Comes from ``EdgeConstraint.pcb_edge_offset`` — no hardcoded values.
    """
    bb = board.get_item_bounding_box(fp)
    cx = fp.position.x / 1e6
    cy = fp.position.y / 1e6

    ref = fp.reference_field.text.value if fp.reference_field else ""

    # Pad positions relative to footprint center
    pad_ys = []
    for p in pads_by_ref.get(ref, []):
        pad_ys.append(p.position.y / 1e6 - cy)

    if not pad_ys:
        # Fallback: use bounding box
        pad_ys = [bb.pos.y / 1e6 - cy, (bb.pos.y + bb.size.y) / 1e6 - cy]

    bbox_min_y = bb.pos.y / 1e6 - cy
    bbox_max_y = (bb.pos.y + bb.size.y) / 1e6 - cy

    return FootprintInfo(
        pad_min_y=min(pad_ys),
        pad_max_y=max(pad_ys),
        bbox_min_y=bbox_min_y,
        bbox_max_y=bbox_max_y,
        pcb_edge_y=pcb_edge_offset,
    )


def match_pads_to_footprints(board, fp_lookup, cfg):
    """Match all board pads to footprints by bounding-box containment.

    Returns a dict of {ref: [pad, ...]} where each pad's position falls
    within the footprint's bounding box (with a small tolerance).
    """
    pads_by_ref = {ref: [] for ref in fp_lookup}
    all_pads = board.get_pads()

    # Pre-compute bounding boxes
    bboxes = {}
    for ref, fp in fp_lookup.items():
        bb = board.get_item_bounding_box(fp)
        # Add 0.5mm tolerance on each side to catch edge pads
        tol = 0.5e6  # 0.5mm in nanometers
        bboxes[ref] = (
            bb.pos.x - tol,
            bb.pos.y - tol,
            bb.pos.x + bb.size.x + tol,
            bb.pos.y + bb.size.y + tol,
        )

    for pad in all_pads:
        px = pad.position.x
        py = pad.position.y
        for ref, (x1, y1, x2, y2) in bboxes.items():
            if x1 <= px <= x2 and y1 <= py <= y2:
                pads_by_ref[ref].append(pad)
                break

    return pads_by_ref


# ---------------------------------------------------------------------------
# Phase functions
# ---------------------------------------------------------------------------

def phase_1_board_outline(board, cfg):
    """Remove existing Edge.Cuts and create a new board outline rectangle."""
    print("\n=== Phase 1: Board outline ===")
    existing = [s for s in board.get_shapes()
                if s.layer == "Edge.Cuts"]
    if existing:
        board.remove_items(existing)
        print(f"  Removed {len(existing)} existing Edge.Cuts shape(s)")

    import uuid as _uuid
    ox, oy = cfg.origin_x, cfg.origin_y
    x2, y2 = ox + cfg.width, oy + cfg.height
    sexp = f'''\t(gr_rect
\t\t(start {ox:.6f} {oy:.6f})
\t\t(end {x2:.6f} {y2:.6f})
\t\t(stroke (width 0.05) (type default))
\t\t(fill none)
\t\t(layer "Edge.Cuts")
\t\t(uuid "{_uuid.uuid4()}")
\t)'''
    board.create_items_raw(sexp)
    print(f"  Board outline: {cfg.width}x{cfg.height}mm at ({cfg.origin_x}, {cfg.origin_y})")


def phase_2_read_geometry(board, fp_lookup, cfg):
    """Read footprint geometry: bounding boxes, pad positions, sizes, origin offsets.

    Returns:
        fp_data:    dict {ref: {"width": float, "height": float}} for zone computation
        fp_sizes:   dict {ref: (width, height)} for group placement
        pads_by_ref: dict {ref: [pad, ...]} for edge placement and verification
        fp_offsets:  dict {ref: (dx, dy)} origin-to-BB-center offset
    """
    print("\n=== Phase 2: Reading footprint geometry ===")
    fp_data = {}
    fp_sizes = {}
    fp_offsets = {}

    for ref, fp in fp_lookup.items():
        w, h = get_fp_size_mm(board, fp)
        fp_offsets[ref] = get_fp_origin_offset(board, fp)
        fp_data[ref] = {"width": w, "height": h}
        fp_sizes[ref] = (w, h)

    pads_by_ref = match_pads_to_footprints(board, fp_lookup, cfg)

    pad_count = sum(len(v) for v in pads_by_ref.values())
    print(f"  Scanned {len(fp_lookup)} footprints, {pad_count} pads matched")
    return fp_data, fp_sizes, pads_by_ref, fp_offsets


def _get_pad_extent_y(board, ref, fp_lookup, pads_by_ref, cfg):
    """Get pad extent above and below footprint center, with margin.

    Returns (extent_above, extent_below) in mm from center.
    Uses actual pad positions when available, falls back to bounding box.
    """
    if pads_by_ref and ref in fp_lookup and ref in pads_by_ref and pads_by_ref[ref]:
        cy = fp_lookup[ref].position.y / 1e6 - cfg.origin_y
        pad_ys = [(p.position.y / 1e6 - cfg.origin_y) for p in pads_by_ref[ref]]
        above = cy - min(pad_ys) + 1  # 1mm margin
        below = max(pad_ys) - cy + 1
        return (above, below)
    # Fallback: use bounding box height from actual footprint geometry
    if ref in fp_lookup:
        _, h = get_fp_size_mm(board, fp_lookup[ref])
        return (h / 2, h / 2)
    return (10, 10)  # last resort default


def phase_3_modules(board, fp_lookup, constraints, cfg, pads_by_ref=None):
    """Place module socket headers based on module constraints.

    Returns a dict of {ref: (x, y)} for placed headers.
    """
    print("\n=== Phase 3: Module placement ===")
    placed = {}

    for mod in constraints.modules():
        h0, h1 = mod.headers[0], mod.headers[1]

        # Compute header width from footprint data
        if h0 in fp_lookup:
            w0, _ = get_fp_size_mm(board, fp_lookup[h0])
        else:
            w0 = 2.0
        hw = w0 / 2.0

        if mod.edge == "left":
            x_outer = hw + mod.body_clearance
            x_inner = x_outer + mod.spacing
            # Use pad extent (not bbox) to compute safe Y — pads may extend
            # beyond the footprint body (e.g. ESP32 2x20 headers)
            # Compute safe Y from asymmetric pad extent
            above, below = _get_pad_extent_y(board, h0, fp_lookup, pads_by_ref, cfg)
            # Y must satisfy: y - above >= 0 AND y + below <= height
            y_min = above
            y_max = cfg.height - below
            y = (y_min + y_max) / 2  # center in available range
            y = max(y_min, min(y_max, y))
        elif mod.edge == "right":
            x_outer = cfg.width - hw - mod.body_clearance
            x_inner = x_outer - mod.spacing
            above, below = _get_pad_extent_y(board, h0, fp_lookup, pads_by_ref, cfg)
            y_min = above
            y_max = cfg.height - below
            y = (y_min + y_max) / 2
            y = max(y_min, min(y_max, y))
        else:
            print(f"  WARNING: Module {mod.name} has unsupported edge '{mod.edge}', skipping")
            continue

        # h0 = outer header, h1 = inner header
        if h0 in fp_lookup:
            place_footprint(board, fp_lookup[h0], x_outer, y, 0, cfg)
            placed[h0] = (x_outer, y)
            print(f"  {h0} ({mod.name} outer) → ({x_outer:.1f}, {y:.1f})")

        if h1 in fp_lookup:
            place_footprint(board, fp_lookup[h1], x_inner, y, 0, cfg)
            placed[h1] = (x_inner, y)
            print(f"  {h1} ({mod.name} inner) → ({x_inner:.1f}, {y:.1f})")

    return placed



def phase_5_edge_connectors(board, fp_lookup, constraints, cfg, pads_by_ref, state=None,
                             fp_sizes=None):
    """Place edge connectors using geometry-aware positioning.

    Auto-distributes connectors along each edge with even spacing.
    Each connector is registered in state immediately after placement so
    subsequent connectors on the same edge see it as a blocker.
    Declaration order determines left-to-right (or top-to-bottom) order.

    Returns a dict of {ref: (x, y)} for placed connectors.
    """
    print("\n=== Phase 5: Edge connectors ===")
    placed = {}
    fp_sizes = fp_sizes or {}

    # Group edges by side
    by_side: dict[str, list] = {}
    for ec in constraints.edges():
        by_side.setdefault(ec.side, []).append(ec)

    exclusions = list(constraints.exclusions())

    for side, edges in by_side.items():
        # Even distribution: divide the edge into N+1 gaps for N connectors
        margin = constraints.mfg().min_edge_clearance + constraints.mfg().min_component_clearance

        if side in ("top", "bottom"):
            axis_length = cfg.width
            # Check both static exclusions and occupied rects (which include
            # resolved anchored exclusions like the cartouche)
            # Find exclusions/rects that touch this edge — they reduce
            # available space for connector distribution along the edge.
            edge_threshold = cfg.height * 0.1  # within 10% of edge = "touching"
            edge_blockers = list(exclusions)
            if state:
                for r in state.occupied:
                    if side == "bottom" and r.y + r.h >= cfg.height - edge_threshold:
                        edge_blockers.append(type('EZ', (), {'x1': r.x, 'y1': r.y, 'x2': r.x + r.w, 'y2': r.y + r.h})())
                    elif side == "top" and r.y <= edge_threshold:
                        edge_blockers.append(type('EZ', (), {'x1': r.x, 'y1': r.y, 'x2': r.x + r.w, 'y2': r.y + r.h})())
            for ex in edge_blockers:
                if side == "bottom" and ex.y2 >= cfg.height - edge_threshold:
                    axis_length = min(axis_length, ex.x1)
                elif side == "top" and ex.y1 <= edge_threshold:
                    axis_length = min(axis_length, ex.x1)
        else:
            axis_length = cfg.height

        # Get widths and depths for all connectors on this side
        widths = []
        for ec in edges:
            if ec.ref in fp_lookup:
                bb = board.get_item_bounding_box(fp_lookup[ec.ref])
                w = (bb.size.x if side in ("top", "bottom") else bb.size.y) / 1e6
                widths.append(w)
            else:
                widths.append(15.0)

        # Find ranges blocked by occupied rects near this edge
        # (module headers, previously-placed connectors, exclusions)
        max_depth = max((bb.size.y if side in ("top", "bottom") else bb.size.x
                         for ec in edges if ec.ref in fp_lookup
                         for bb in [board.get_item_bounding_box(fp_lookup[ec.ref])]),
                        default=20e6) / 1e6 + 2
        blocked_ranges = []
        if state:
            for r in state.occupied:
                # Skip roofed body rects (module bodies under headers) — edge
                # connectors can physically overhang above header pins on Z axis.
                # Only block against actual pin rects (no max_height).
                if r.max_height is not None:
                    continue
                PAD = 0.3  # clearance margin around header pins
                if side == "top" and r.y < max_depth:
                    blocked_ranges.append((r.x - PAD, r.x + r.w + PAD))
                elif side == "bottom" and r.y + r.h > cfg.height - max_depth:
                    blocked_ranges.append((r.x - PAD, r.x + r.w + PAD))
                elif side == "left" and r.x < max_depth:
                    blocked_ranges.append((r.y - PAD, r.y + r.h + PAD))
                elif side == "right" and r.x + r.w > cfg.width - max_depth:
                    blocked_ranges.append((r.y - PAD, r.y + r.h + PAD))
        blocked_ranges.sort()

        # Merge overlapping blocked ranges
        merged = []
        for start, end in blocked_ranges:
            if merged and start <= merged[-1][1]:
                merged[-1] = (merged[-1][0], max(merged[-1][1], end))
            else:
                merged.append((start, end))

        # Compute available segments (axis minus blocked ranges)
        available = []
        cursor = margin
        for bstart, bend in merged:
            if bstart > cursor:
                available.append((cursor, bstart))
            cursor = max(cursor, bend)
        if cursor < axis_length - margin:
            available.append((cursor, axis_length - margin))

        # Distribute connectors across available segments
        total_available = sum(e - s for s, e in available)
        total_width = sum(widths)
        n = len(edges)

        # Assign each connector to a segment that fits it, then
        # distribute evenly within each segment.
        # First pass: assign connectors to segments (largest-first for best fit)
        seg_assignments = [None] * n  # segment index per connector
        seg_remaining = [(s, e, e - s) for s, e in available]  # (start, end, remaining_space)

        # Sort connector indices by width (largest first) for assignment
        sorted_idxs = sorted(range(n), key=lambda i: -widths[i])
        for ci in sorted_idxs:
            w = widths[ci]
            # Find the smallest segment that fits this connector
            best_seg = None
            best_remaining = float('inf')
            for si, (ss, se, rem) in enumerate(seg_remaining):
                if rem >= w and rem < best_remaining:
                    best_seg = si
                    best_remaining = rem
            if best_seg is not None:
                seg_assignments[ci] = best_seg
                ss, se, rem = seg_remaining[best_seg]
                seg_remaining[best_seg] = (ss, se, rem - w - 0.5)  # subtract width + 0.5mm gap
            else:
                seg_assignments[ci] = 0  # fallback to first segment

        # Second pass: within each segment, position connectors in declaration order
        positions_along = [0.0] * n
        for si, (ss, se) in enumerate(available):
            # Get connectors assigned to this segment, in declaration order
            seg_conns = [(ci, widths[ci]) for ci in range(n) if seg_assignments[ci] == si]
            if not seg_conns:
                continue
            total_w = sum(w for _, w in seg_conns)
            seg_len = se - ss
            gap = max(0.5, (seg_len - total_w) / (len(seg_conns) + 1))
            cursor = ss
            for ci, w in seg_conns:
                cursor += gap
                positions_along[ci] = cursor + w / 2
                cursor += w

        for i, ec in enumerate(edges):
            position_along = positions_along[i]
            if ec.ref not in fp_lookup:
                print(f"  WARNING: {ec.ref} not found in board footprints")
                continue

            fp = fp_lookup[ec.ref]

            # Step 1: Determine rotation for this edge
            if ec.rotation is not None:
                rotation = ec.rotation
            elif side == "top":
                rotation = 180
            elif side == "bottom":
                rotation = 0
            elif side == "left":
                rotation = 90
            else:
                rotation = 270

            # Step 2: Temporarily place at board center with correct rotation
            # so we can read pad positions relative to center in the correct orientation
            temp_x, temp_y = cfg.width / 2, cfg.height / 2
            place_footprint(board, fp, temp_x, temp_y, rotation, cfg)

            # Step 3: Re-read pad positions to get accurate geometry at this rotation
            pads_by_ref_new = match_pads_to_footprints(board, {ec.ref: fp}, cfg)
            fp_info = get_footprint_info(board, fp, cfg, pads_by_ref_new,
                                         pcb_edge_offset=ec.pcb_edge_offset)

            # Step 4: Compute depth from edge
            # Use the LARGER of pad extent and body extent to ensure nothing
            # overhangs the board edge. Only pcb_edge_marker allows overhang.
            EDGE_MARGIN = 0.3  # mm clearance from board edge
            if side == "top":
                if ec.align == "pcb_edge_marker" and fp_info.pcb_edge_y is not None:
                    y = fp_info.pcb_edge_y
                else:
                    # Use whichever is larger: pad extent or body extent
                    extent = max(-fp_info.pad_min_y, -fp_info.bbox_min_y)
                    y = extent + EDGE_MARGIN
            elif side == "bottom":
                if ec.align == "pcb_edge_marker" and fp_info.pcb_edge_y is not None:
                    y = cfg.height - fp_info.pcb_edge_y
                else:
                    extent = max(fp_info.pad_max_y, fp_info.bbox_max_y)
                    y = cfg.height - extent - EDGE_MARGIN
            elif side == "left":
                extent = max(-fp_info.pad_min_y, -fp_info.bbox_min_y)
                x_depth = extent + EDGE_MARGIN
            elif side == "right":
                extent = max(fp_info.pad_max_y, fp_info.bbox_max_y)
                x_depth = cfg.width - extent - EDGE_MARGIN

            # Step 5: Position along edge + depth from edge
            if side in ("top", "bottom"):
                x = ec.position if ec.position is not None else position_along
                # y already set above
            else:
                y = ec.position if ec.position is not None else position_along
                x = x_depth

            # Step 6: Final placement
            place_footprint(board, fp, x, y, rotation, cfg)
            placed[ec.ref] = (x, y)
            print(f"  {ec.ref} ({ec.label}) → ({x:.1f}, {y:.1f}) rot={rotation:.0f}°"
                  f"  [{ec.side}/{ec.align}] pad_above={-fp_info.pad_min_y:.1f}mm body_above={-fp_info.bbox_min_y:.1f}mm")

            # Register immediately so next connector sees this as a blocker
            if state is not None:
                register_in_state(state, board, fp, ec.ref, x, y, fp_sizes, cfg, fixed=True)

    return placed



def phase_8_copper_zones(board, cfg):
    """Create copper zones per stackup configuration and fill them."""
    print("\n=== Phase 8: Copper zones ===")

    # Remove existing zones
    existing_zones = board.get_zones()
    if existing_zones:
        board.remove_items(existing_zones)
        print(f"  Removed {len(existing_zones)} existing zone(s)")

    nets = board.get_nets()

    def find_net(name):
        for n in nets:
            if n.name == name:
                return n
        return None

    gnd_net = find_net("GND")
    v33_net = find_net("+3V3")

    if not gnd_net:
        print("  WARNING: GND net not found, skipping zone creation")
        return
    if not v33_net:
        print("  WARNING: +3V3 net not found, skipping +3V3 zone")

    # Board outline corners in nanometers
    ox = cfg.origin_x
    oy = cfg.origin_y
    corners = [
        (ox, oy),
        (ox + cfg.width, oy),
        (ox + cfg.width, oy + cfg.height),
        (ox, oy + cfg.height),
    ]

    def make_zone(net, layer_name, label):
        import uuid
        pts = " ".join(f"(xy {x} {y})" for x, y in corners)
        sexp = f'''\t(zone
\t\t(net "{net.name}")
\t\t(layer "{layer_name}")
\t\t(uuid "{uuid.uuid4()}")
\t\t(hatch edge 0.5)
\t\t(connect_pads
\t\t\t(clearance 0.15)
\t\t)
\t\t(min_thickness 0.25)
\t\t(fill yes
\t\t\t(thermal_gap 0)
\t\t\t(thermal_bridge_width 0)
\t\t\t(island_removal_mode 0)
\t\t)
\t\t(polygon
\t\t\t(pts {pts})
\t\t)
\t)'''
        board.create_items_raw(sexp)
        print(f"  Created {label} zone on {layer_name}")

    # Layer mapping from stackup config
    stackup = cfg.stackup
    for layer_name, layer_cfg in stackup.items():
        kicad_layer = layer_name  # Use actual KiCad layer name (no BL_ prefix)

        if layer_cfg.get("type") == "plane":
            net_name = layer_cfg.get("net")
            net = find_net(net_name) if net_name else None
            if net:
                make_zone(net, kicad_layer, f"{net_name} plane")
            else:
                print(f"  WARNING: Net '{net_name}' not found for plane on {layer_name}")
        elif layer_cfg.get("pour"):
            pour_net_name = layer_cfg["pour"]
            pour_net = find_net(pour_net_name)
            if pour_net:
                make_zone(pour_net, kicad_layer, f"{pour_net_name} pour")
            else:
                print(f"  WARNING: Net '{pour_net_name}' not found for pour on {layer_name}")

    # Fill all zones
    board.refill_zones()
    print("  Zones filled")


def phase_9_silkscreen(board, cfg, constraints, placed, state, cartouche_data=None):
    """Remove existing silkscreen items and create new ones."""
    print("\n=== Phase 9: Silkscreen ===")

    silk_layers = ("F.SilkS", "B.SilkS")

    # Remove existing board-level silkscreen text and shapes
    existing_text = [t for t in board.get_text() if t.layer in silk_layers]
    existing_shapes = [s for s in board.get_shapes() if s.layer in silk_layers]
    to_remove = existing_text + existing_shapes
    if to_remove:
        board.remove_items(to_remove)
        print(f"  Removed {len(to_remove)} existing silkscreen item(s)")

    theme = cfg.theme

    # Helper: create a silkscreen text item
    # Text alignment constants (from protobuf enum)
    HA_LEFT, HA_CENTER, HA_RIGHT = 1, 2, 3
    VA_TOP, VA_CENTER, VA_BOTTOM = 1, 2, 3

    def create_text(text, x, y, size_mm, bold=False, layer='F.SilkS',
                    h_align=None, v_align=None):
        import uuid as _uuid
        ax = cfg.origin_x + x
        ay = cfg.origin_y + y
        font_name = theme.get("font", "JetBrains Mono")
        thickness = round(size_mm * 0.15, 3)
        bold_str = "\n\t\t\t\t(bold yes)" if bold else ""
        # Map alignment ints to KiCad strings
        ha_map = {1: "left", 2: "center", 3: "right"}
        va_map = {1: "top", 2: "center", 3: "bottom"}
        justify_parts = []
        if h_align and h_align != 2:
            justify_parts.append(ha_map.get(h_align, "center"))
        if v_align and v_align != 2:
            justify_parts.append(va_map.get(v_align, "center"))
        justify = f'\n\t\t\t(justify {" ".join(justify_parts)})' if justify_parts else ""
        sexp = f'''\t(gr_text "{text}"
\t\t(at {ax:.6f} {ay:.6f})
\t\t(layer "{layer}")
\t\t(uuid "{_uuid.uuid4()}")
\t\t(effects
\t\t\t(font
\t\t\t\t(face "{font_name}")
\t\t\t\t(size {size_mm} {size_mm})
\t\t\t\t(thickness {thickness}){bold_str}
\t\t\t){justify}
\t\t)
\t)'''
        board.create_items_raw(sexp)

    # Helper: create a silkscreen line segment
    def create_line(x1, y1, x2, y2, width_mm, layer='F.SilkS'):
        import uuid as _uuid
        sexp = f'''\t(gr_line
\t\t(start {cfg.origin_x + x1:.6f} {cfg.origin_y + y1:.6f})
\t\t(end {cfg.origin_x + x2:.6f} {cfg.origin_y + y2:.6f})
\t\t(stroke (width {width_mm}) (type default))
\t\t(layer "{layer}")
\t\t(uuid "{_uuid.uuid4()}")
\t)'''
        board.create_items_raw(sexp)

    # --- Cartouche ---
    if cartouche_data is None:
        # Fallback: compute cartouche if not pre-computed
        cart_width = cfg.width * 0.4
        cart_height = cfg.height * 0.25
        clear_zone = {
            "x1": cfg.width - cart_width - 1,
            "y1": cfg.height - cart_height - 1,
            "x2": cfg.width - 1,
            "y2": cfg.height - 1,
        }
        cartouche_data = compute_cartouche(theme, clear_zone)
    if True:  # always place cartouche
        cartouche = cartouche_data

        # Draw border and divider lines
        for line in cartouche["lines"]:
            create_line(line["x1"], line["y1"], line["x2"], line["y2"], line["width"])

        # Draw text items with alignment
        align_map = {"left": HA_LEFT, "center": HA_CENTER, "right": HA_RIGHT}
        for txt in cartouche["texts"]:
            ha = align_map.get(txt.get("h_align", "center"), HA_CENTER)
            create_text(txt["text"], txt["x"], txt["y"], txt["size"],
                        bold=txt.get("bold", False), h_align=ha)

        print(f"  Cartouche: {len(cartouche['lines'])} lines, {len(cartouche['texts'])} texts")

    # --- Connector labels ---
    labels = compute_labels(constraints, placed)
    for lbl in labels:
        create_text(lbl["text"], lbl["x"], lbl["y"], lbl["size"])
    print(f"  Connector labels: {len(labels)}")

    # --- Back silkscreen ---
    back_items = compute_back_silkscreen(theme, cfg.width, cfg.height)
    for item in back_items:
        create_text(item["text"], item["x"], item["y"], item["size"],
                    bold=item.get("bold", False), layer='B.SilkS')
    print(f"  Back silkscreen: {len(back_items)} items")


def phase_10_verify(board, fp_lookup, fp_sizes, placed, cfg):
    """Collect pad positions and run verification checks."""
    print("\n=== Phase 10: Verification ===")

    # Check board edge violations using ACTUAL KiCad bounding boxes
    edge_violations = []
    for ref, fp in fp_lookup.items():
        bb = board.get_item_bounding_box(fp)
        x1 = bb.pos.x / 1e6 - cfg.origin_x
        y1 = bb.pos.y / 1e6 - cfg.origin_y
        x2 = x1 + bb.size.x / 1e6
        y2 = y1 + bb.size.y / 1e6
        issues = []
        if x1 < -0.5: issues.append(f"left by {-x1:.1f}mm")
        if y1 < -0.5: issues.append(f"top by {-y1:.1f}mm")
        if x2 > cfg.width + 0.5: issues.append(f"right by {x2-cfg.width:.1f}mm")
        if y2 > cfg.height + 0.5: issues.append(f"bottom by {y2-cfg.height:.1f}mm")
        if issues:
            edge_violations.append(f"{ref} body extends past {', '.join(issues)}")

    # Check overlaps using ACTUAL KiCad bounding boxes
    overlap_violations = []
    refs_list = list(fp_lookup.keys())
    for i in range(len(refs_list)):
        bb_a = board.get_item_bounding_box(fp_lookup[refs_list[i]])
        ax1 = bb_a.pos.x / 1e6 - cfg.origin_x
        ay1 = bb_a.pos.y / 1e6 - cfg.origin_y
        aw = bb_a.size.x / 1e6
        ah = bb_a.size.y / 1e6
        for j in range(i + 1, len(refs_list)):
            bb_b = board.get_item_bounding_box(fp_lookup[refs_list[j]])
            bx1 = bb_b.pos.x / 1e6 - cfg.origin_x
            by1 = bb_b.pos.y / 1e6 - cfg.origin_y
            bw = bb_b.size.x / 1e6
            bh = bb_b.size.y / 1e6
            ox = min(ax1+aw, bx1+bw) - max(ax1, bx1)
            oy = min(ay1+ah, by1+bh) - max(ay1, by1)
            if ox > 0.1 and oy > 0.1:
                overlap_violations.append(
                    f"{refs_list[i]} and {refs_list[j]} overlap by {ox:.1f}x{oy:.1f}mm")

    if edge_violations:
        print(f"  EDGE VIOLATIONS ({len(edge_violations)}):")
        for v in edge_violations:
            print(f"    {v}")

    if overlap_violations:
        print(f"  OVERLAPS ({len(overlap_violations)}):")
        for v in overlap_violations:
            print(f"    {v}")

    ok = not edge_violations and not overlap_violations
    if ok:
        print("  ALL CHECKS PASSED (verified against KiCad bounding boxes)")
    else:
        total = len(edge_violations) + len(overlap_violations)
        print(f"  {total} total violation(s)")

    return {"ok": ok, "edge_violations": edge_violations, "overlaps": overlap_violations}

    return result


# ---------------------------------------------------------------------------
# Analytical placement (Phase 2 replacement)
# ---------------------------------------------------------------------------

def phase_2_analytical(board, fp_lookup, constraints, cfg, state, placed,
                       fp_sizes, fp_offsets, netlist, component_heights,
                       routing_feedback=None):
    """Replace group + near-constraint placement with analytical optimisation.

    Builds the full component list (fixed anchors + movable), constructs the
    AnalyticalPlacer, runs Nesterov gradient descent, and writes positions
    back to KiCad via kipy.

    Raises ImportError if PyTorch is not available.
    """
    import torch
    from placer.analytical import AnalyticalPlacer

    print("\n=== Phase 2: Analytical placement ===")

    # --- 1. Build component lists ---
    # Identify refs that are already anchored (edge connectors, module headers)
    anchored_refs = set()
    for mod in constraints.modules():
        for href in mod.headers:
            anchored_refs.add(href)
    for ec in constraints.edges():
        anchored_refs.add(ec.ref)

    # All footprint refs in deterministic order
    comp_refs = sorted(fp_lookup.keys())
    comp_widths_mm = []
    comp_heights_mm = []
    fixed_mask = []

    for ref in comp_refs:
        w, h = fp_sizes.get(ref, (2.0, 2.0))
        comp_widths_mm.append(w)
        comp_heights_mm.append(h)
        fixed_mask.append(ref in anchored_refs or ref in placed)

    num_fixed = sum(fixed_mask)
    num_movable = len(comp_refs) - num_fixed
    print(f"  {len(comp_refs)} components ({num_fixed} fixed, {num_movable} movable)")

    # --- 2. Netlist is already extracted (passed in) ---

    # --- 3. Map near-constraints to index pairs ---
    ref_to_idx = {ref: i for i, ref in enumerate(comp_refs)}
    near_pairs = []
    near_max_dists = []
    for nc in constraints.near_constraints():
        if nc.ref in ref_to_idx and nc.target in ref_to_idx:
            near_pairs.append((ref_to_idx[nc.ref], ref_to_idx[nc.target]))
            near_max_dists.append(nc.max_distance)
    print(f"  {len(near_pairs)} near-constraint pairs")

    # --- 4. Identify BGAs (pad count > 16 or name heuristic) ---
    bga_indices = []
    bga_radii_mm = []
    bga_escape_mm = []
    for i, ref in enumerate(comp_refs):
        fp = fp_lookup[ref]
        fp_str = str(fp)
        is_bga = "BGA" in fp_str.upper() or "QFN" in fp_str.upper()
        if not is_bga:
            # Check pad count via bounding box heuristic — large components
            w, h = fp_sizes.get(ref, (2.0, 2.0))
            if w > 8 and h > 8:
                is_bga = True
        if is_bga:
            w, h = fp_sizes.get(ref, (2.0, 2.0))
            radius = max(w, h) / 2.0
            bga_indices.append(i)
            bga_radii_mm.append(radius)
            bga_escape_mm.append(radius + 2.0)  # 2mm escape clearance
    if bga_indices:
        print(f"  {len(bga_indices)} BGA/QFN components identified")

    # --- 4b. Build zone pad list for RUDY supply reduction ---
    # Use board.get_pads() to get all pads with their net assignments
    POWER_NETS = frozenset({'GND', '+3V3', '+1V2', '+1V8', '+2V5', '+5V', 'HDMI_5V'})
    zone_pads = []
    try:
        all_pads = board.get_pads()
        for pad in all_pads:
            net_name = pad.net.name if hasattr(pad, 'net') and pad.net else ""
            if any(pn in net_name for pn in POWER_NETS):
                pad_x = pad.position.x / 1e6 - cfg.origin_x
                pad_y = pad.position.y / 1e6 - cfg.origin_y
                # Get pad size from padstack copper layer
                cl = pad.padstack.copper_layers[0] if pad.padstack.copper_layers else None
                if cl and hasattr(cl, 'size'):
                    pad_r = max(cl.size.x, cl.size.y) / 2e6 + 0.15  # mm, radius + clearance
                else:
                    pad_r = 0.4  # fallback: 0.25mm pad + 0.15mm clearance
                zone_pads.append({
                    'x_um': pad_x * 1000.0,
                    'y_um': pad_y * 1000.0,
                    'radius_um': pad_r * 1000.0,
                })
    except Exception as e:
        print(f"  WARNING: Could not build zone pad list: {e}")
    if zone_pads:
        print(f"  {len(zone_pads)} zone-connected pads for RUDY supply reduction")

    # --- 4c. Compute BGA escape corridors ---
    from placer.bga import compute_escape_corridors
    escape_corridors = []
    for i in bga_indices:
        ref = comp_refs[i]
        if ref not in fp_lookup:
            continue
        fp = fp_lookup[ref]
        # Get pad positions via bounding box center — BGA pads are regular grid
        try:
            bbox = board.get_item_bounding_box(fp)
            fp_cx = bbox.pos.x / 1e6 - cfg.origin_x
            fp_cy = bbox.pos.y / 1e6 - cfg.origin_y
            # Get pads for this footprint from the all_pads list
            fp_pads = [p for p in all_pads
                       if hasattr(p, 'id') and hasattr(fp, 'id')]
        except Exception:
            fp_cx, fp_cy = fp_sizes.get(ref, (0, 0))
            fp_cx, fp_cy = fp_cx / 2, fp_cy / 2

        # Use footprint size to estimate BGA pad grid
        w, h = fp_sizes.get(ref, (5.0, 5.0))
        # Create escape corridors for the 4 edges of the BGA
        half_w, half_h = w / 2, h / 2
        fp_x = fp.position.x / 1e6 - cfg.origin_x
        fp_y = fp.position.y / 1e6 - cfg.origin_y
        # Simple: corridors extending from each edge
        for dx in [-half_w, 0, half_w]:
            escape_corridors.append((fp_x + dx - 0.25, fp_y - half_h - 1.0,
                                     fp_x + dx + 0.25, fp_y - half_h))  # up
            escape_corridors.append((fp_x + dx - 0.25, fp_y + half_h,
                                     fp_x + dx + 0.25, fp_y + half_h + 1.0))  # down
    if escape_corridors:
        print(f"  {len(escape_corridors)} BGA escape corridor soft exclusions")

    # --- 5. Collect exclusion zones ---
    exclusions = [(ez.x1, ez.y1, ez.x2, ez.y2) for ez in constraints.exclusions()]
    # Add resolved anchored exclusions from state
    for r in state.occupied:
        if r.name in ("cartouche",) or r.name.endswith("_body"):
            exclusions.append((r.x, r.y, r.x + r.w, r.y + r.h))
    print(f"  {len(exclusions)} exclusion zones")

    # --- 6. Warm start ---
    # Round 1: V3 greedy placement. Round 2+: use existing board positions (from previous round).
    skip_v3 = routing_feedback is not None
    if skip_v3:
        print("  Skipping V3 warm start (using previous round positions + routing feedback)")
    else:
        print("  Running V3 greedy placement for warm start...")
    import torch as _torch
    from placer.groups import place_group
    from placer.near import place_near
    from graphlib import TopologicalSorter

    # Create a temporary state for V3 placement
    v3_state = PlacementState(cfg.width, cfg.height, constraints.mfg())
    # Register fixed components in V3 state
    for ref in list(placed.keys()):
        if ref in fp_lookup:
            register_in_state(v3_state, board, fp_lookup[ref], ref,
                              placed[ref][0], placed[ref][1], fp_sizes, cfg, fixed=True)
    # Register exclusions
    for r in state.occupied:
        if r.fixed and r.name not in placed:
            v3_state.place(r.name, r.x, r.y, r.w, r.h, fixed=True)

    v3_placed = dict(placed)  # copy fixed positions
    if not skip_v3:
        for grp in constraints.groups():
            try:
                result = place_group(grp, v3_state, fp_sizes, constraints, cfg, component_heights)
                for ref, cx, cy, rotation in result:
                    v3_placed[ref] = (cx, cy)
                    if ref in fp_lookup:
                        dx, dy = fp_offsets.get(ref, (0, 0))
                        place_footprint(board, fp_lookup[ref], cx - dx, cy - dy, rotation, cfg)
                        register_in_state(v3_state, board, fp_lookup[ref], ref, cx, cy, fp_sizes, cfg)
            except Exception as e:
                print(f"    V3 group '{grp.name}' failed: {e}")

        # V3 near-constraints
        near_deps = {}
        near_lookup = {}
        for nc in constraints.near_constraints():
            near_deps.setdefault(nc.ref, set()).add(nc.target)
            near_lookup[nc.ref] = nc
        ts = TopologicalSorter(near_deps)
        for ref in ts.static_order():
            if ref not in near_lookup:
                continue
            nc = near_lookup[ref]
            target_rect = v3_state.get(nc.target)
            if target_rect is None and nc.target in v3_placed:
                target_pos = v3_placed[nc.target]
            elif target_rect:
                target_pos = (target_rect.x + target_rect.w/2, target_rect.y + target_rect.h/2)
            else:
                continue
            if ref not in fp_lookup:
                continue
        fp_size = fp_sizes.get(ref, (2, 1))
        pos = place_near(target_pos, fp_size, nc.max_distance, v3_state)
        if pos:
            cx, cy = pos
            v3_placed[ref] = (cx, cy)
            dx, dy = fp_offsets.get(ref, (0, 0))
            place_footprint(board, fp_lookup[ref], cx - dx, cy - dy, 0, cfg)
            register_in_state(v3_state, board, fp_lookup[ref], ref, cx, cy, fp_sizes, cfg)

        v3_wl_refs = [ref for ref in comp_refs if ref in v3_placed]
        print(f"  V3 placed {len(v3_placed)} components")
    else:
        # Round 2+: warm-start from existing board positions
        for ref in comp_refs:
            if ref in fp_lookup and ref not in v3_placed:
                fp = fp_lookup[ref]
                cx = fp.position.x / 1e6 - cfg.origin_x
                cy = fp.position.y / 1e6 - cfg.origin_y
                v3_placed[ref] = (cx, cy)
        print(f"  Warm start from {len(v3_placed)} existing positions")

    # --- 7. Create analytical placer with V3 warm start ---
    _device = _torch.device('cpu')
    print(f"  Device: {_device}")

    placer = AnalyticalPlacer(
        board_w_mm=cfg.width,
        board_h_mm=cfg.height,
        comp_refs=comp_refs,
        comp_widths_mm=comp_widths_mm,
        comp_heights_mm=comp_heights_mm,
        fixed_mask=fixed_mask,
        netlist=netlist,
        near_pairs=near_pairs,
        near_max_dists=near_max_dists,
        bga_indices=bga_indices,
        bga_radii_mm=bga_radii_mm,
        bga_escape_mm=bga_escape_mm,
        exclusions=exclusions,
        max_iterations=cfg.analytical_max_iterations,
        device=_device,
        routing_feedback=routing_feedback,
        zone_pads=zone_pads,
        escape_corridors=escape_corridors,
        macro_halo_mm=cfg.analytical_macro_halo_mm,
        w_xing=cfg.analytical_net_crossing_weight,
        xing_overflow_threshold=cfg.analytical_net_crossing_overflow_threshold,
    )
    placer._lr_scale = getattr(cfg, 'analytical_lr_scale', 1.0)
    # Warm start: ALL components get V3 positions (not just fixed)
    for i, ref in enumerate(comp_refs):
        if ref in v3_placed:
            placer.initial_positions_mm[i] = _torch.tensor(v3_placed[ref])
        elif ref in fp_lookup:
            fp = fp_lookup[ref]
            placer.initial_positions_mm[i, 0] = fp.position.x / 1e6 - cfg.origin_x
            placer.initial_positions_mm[i, 1] = fp.position.y / 1e6 - cfg.origin_y

    positions = placer.place()  # (N, 2) in mm

    # --- 8. Write positions back to KiCad ---
    placed_count = 0
    for i, ref in enumerate(comp_refs):
        if fixed_mask[i]:
            continue  # don't move fixed components
        cx, cy = positions[i, 0].item(), positions[i, 1].item()
        if ref in fp_lookup:
            dx, dy = fp_offsets.get(ref, (0, 0))
            place_footprint(board, fp_lookup[ref], cx - dx, cy - dy, 0, cfg)
            register_in_state(state, board, fp_lookup[ref], ref, cx, cy, fp_sizes, cfg)
            register_label_in_state(state, board, fp_lookup[ref], ref, cfg)
            placed[ref] = (cx, cy)
            placed_count += 1

    # --- 9. Print diagnostics ---
    if placer.diagnostics:
        last = placer.diagnostics[-1]
        print(f"  Iterations: {last['iteration']}")
        print(f"  Final HPWL (LSE): {last['wl']:.2f}")
        print(f"  Final overflow: {last['overflow']:.4f}")
        print(f"  Final loss: {last['total_loss']:.2f}")
    print(f"  Placed {placed_count} components via analytical placer")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    cfg = BoardConfig()
    constraints = kvm_constraints()

    print(f"Board: {cfg.width}x{cfg.height}mm, {cfg.layers} layers")
    print(f"Origin: ({cfg.origin_x}, {cfg.origin_y})")
    print(f"Constraints: {len(list(constraints.edges()))} edges, "
          f"{len(list(constraints.groups()))} groups, "
          f"{len(list(constraints.near_constraints()))} near, "
          f"{len(list(constraints.modules()))} modules")

    # Load PCB file directly (no KiCad GUI needed)
    root = os.path.dirname(os.path.dirname(_SCRIPT_DIR))
    pcb_path = os.path.join(root, "hardware", "kvm-carrier.kicad_pcb")
    if not os.path.exists(pcb_path):
        print(f"ERROR: PCB file not found: {pcb_path}")
        return 1
    board = PCBEditor(pcb_path)
    fp_lookup = build_fp_lookup(board)
    print(f"Loaded PCB. {len(fp_lookup)} footprints found.")

    # Progress reporting for dev server
    from pipeline_progress import PipelineProgress
    progress = PipelineProgress(reset=True)  # Layout is first — reset progress

    def _render_progress(step_name):
        """Save board and render a snapshot for the dev server."""
        try:
            board.save()
            import subprocess
            safe = step_name.lower().replace(' ', '-')
            render_name = f"layout-{safe}.png"
            render_path = os.path.join(root, "site", "public", "pcb", render_name)
            subprocess.run([
                "kicad-cli", "pcb", "render", pcb_path,
                "-o", render_path, "--width", "1600", "--height", "1200"
            ], timeout=30, capture_output=True)
            progress.render_available(render_name, step_name)
        except Exception:
            pass

    # Phase 1: Board outline
    progress.start_step("Board outline", "layout")
    phase_1_board_outline(board, cfg)
    progress.complete_step("Board outline")

    # Construct PlacementState for V2 occupied-rectangle tracking
    state = PlacementState(cfg.width, cfg.height, constraints.mfg())

    # Phase 2: Read footprint geometry
    progress.start_step("Read geometry", "layout")
    fp_data, fp_sizes, pads_by_ref, fp_offsets = phase_2_read_geometry(board, fp_lookup, cfg)
    progress.complete_step("Read geometry")

    # Build component height estimates for clearance filtering
    component_heights = {}
    for ref in fp_lookup:
        component_heights[ref] = get_component_height(ref, str(fp_lookup[ref]))

    # Phase 1a: Module headers
    progress.start_step("Module headers", "layout")
    placed = phase_3_modules(board, fp_lookup, constraints, cfg, pads_by_ref)
    progress.complete_step("Module headers")

    # Register module headers and bodies in PlacementState
    for mod in constraints.modules():
        for href in mod.headers:
            if href in placed and href in fp_lookup:
                cx, cy = placed[href]
                register_in_state(state, board, fp_lookup[href], href, cx, cy, fp_sizes, cfg, fixed=True)
                register_label_in_state(state, board, fp_lookup[href], href, cfg)
        # Register module body as roofed space (clamped to board bounds)
        h0, h1 = mod.headers
        r0, r1 = state.get(h0), state.get(h1)
        if r0 and r1:
            left = r0 if r0.x < r1.x else r1
            right = r1 if r0.x < r1.x else r0
            body_x = max(0, left.x + left.w)
            body_y = max(0, min(left.y, right.y))
            body_x2 = min(cfg.width, right.x)
            body_y2 = min(cfg.height, max(left.y + left.h, right.y + right.h))
            body_w = body_x2 - body_x
            body_h = body_y2 - body_y
            if body_w > 0 and body_h > 0:
                state.place(f"{mod.name}_body", body_x, body_y, body_w, body_h,
                            max_height=mod.body_clearance)

    # Resolve anchored exclusions and register all exclusions in state
    placed_positions = {ref: placed[ref] for ref in placed}
    resolved = resolve_exclusions(list(constraints.anchored_exclusions()), cfg, placed_positions)
    for ez in list(constraints.exclusions()) + resolved:
        state.place(ez.name, ez.x1, ez.y1, ez.x2 - ez.x1, ez.y2 - ez.y1, fixed=True)
        print(f"  Exclusion '{ez.name}': ({ez.x1:.1f},{ez.y1:.1f})-({ez.x2:.1f},{ez.y2:.1f})")

    # Compute cartouche from exclusion bounds (if a cartouche exclusion exists)
    cart_rect = state.get("cartouche")
    if cart_rect:
        cart_clear_zone = {"x1": cart_rect.x, "y1": cart_rect.y,
                           "x2": cart_rect.x + cart_rect.w, "y2": cart_rect.y + cart_rect.h}
    else:
        # Auto-infer cartouche exclusion (40% of width, 25% of height, bottom-right)
        cart_width = cfg.width * 0.4
        cart_height = cfg.height * 0.25
        cart_clear_zone = {"x1": cfg.width - cart_width - 1, "y1": cfg.height - cart_height - 1,
                           "x2": cfg.width - 1, "y2": cfg.height - 1}
        state.place("cartouche", cart_clear_zone["x1"], cart_clear_zone["y1"],
                    cart_width, cart_height, fixed=True)
        print(f"  Auto cartouche exclusion: ({cart_clear_zone['x1']:.1f},{cart_clear_zone['y1']:.1f})-({cart_clear_zone['x2']:.1f},{cart_clear_zone['y2']:.1f})")
    cartouche_data = compute_cartouche(cfg.theme, cart_clear_zone)

    # Phase 1b: Edge connectors (each registered in state immediately after placement)
    progress.start_step("Edge connectors", "layout")
    edge_placed = phase_5_edge_connectors(board, fp_lookup, constraints, cfg, pads_by_ref, state,
                                           fp_sizes=fp_sizes)
    placed.update(edge_placed)
    progress.complete_step("Edge connectors")
    _render_progress("edge connectors")

    # Register labels for edge connectors (bodies already registered inside phase_5)
    for ref, (cx, cy) in edge_placed.items():
        if ref in fp_lookup:
            register_label_in_state(state, board, fp_lookup[ref], ref, cfg)

    # Extract netlist for routing-aware placement
    from placer.netlist import Netlist
    print("\n=== Netlist extraction ===")
    netlist = Netlist.from_board(board, cfg)
    print(f"  {len(netlist.nets)} nets, {len(netlist.ref_nets)} refs with connectivity")

    # Load routing feedback from previous iteration (if available)
    routing_feedback = None
    feedback_path = os.environ.get("ROUTING_FEEDBACK")
    if feedback_path and os.path.exists(feedback_path):
        import json
        with open(feedback_path) as f:
            routing_feedback = json.load(f)
        print(f"  Loaded routing feedback from {feedback_path}")

    # Iteration loop overrides: fewer iterations and lower LR for feedback rounds
    # so the placer nudges components instead of re-solving from scratch
    if os.environ.get("PLACER_MAX_ITER"):
        cfg.analytical_max_iterations = int(os.environ["PLACER_MAX_ITER"])
    if os.environ.get("PLACER_LR_SCALE"):
        cfg.analytical_lr_scale = float(os.environ["PLACER_LR_SCALE"])

    # Phase 2: Analytical placement (group + near-constraints in one pass)
    # Falls back to V3 group placement if PyTorch is not available.
    progress.start_step("Analytical placement", "layout")
    try:
        phase_2_analytical(board, fp_lookup, constraints, cfg, state, placed,
                           fp_sizes, fp_offsets, netlist, component_heights,
                           routing_feedback=routing_feedback)
    except ImportError as e:
        print(f"  PyTorch not available ({e}), falling back to V3 group placement")

        # V3 group placement
        print("\n=== Phase 2: Group placement (routing-aware) ===")
        group_placed = {}
        for grp in constraints.groups():
            try:
                result = place_group(grp, state, fp_sizes, constraints, cfg, component_heights,
                                     netlist=netlist, placed_positions=placed)
                for ref, cx, cy, rotation in result:
                    if ref in fp_lookup:
                        dx, dy = fp_offsets.get(ref, (0, 0))
                        place_footprint(board, fp_lookup[ref], cx - dx, cy - dy, rotation, cfg)
                        group_placed[ref] = (cx, cy)
                        register_label_in_state(state, board, fp_lookup[ref], ref, cfg)
                xs = [cx for _, cx, _, _ in result]
                ys = [cy for _, _, cy, _ in result]
                print(f"  {grp.name}: {len(result)} refs x=[{min(xs):.1f}..{max(xs):.1f}] y=[{min(ys):.1f}..{max(ys):.1f}]")
            except Exception as e:
                print(f"  WARNING: Could not place group '{grp.name}': {e}")
        placed.update(group_placed)

        # V3 near-constraint placement (topologically sorted)
        print("\n=== Phase 2b: Near-constraint placement ===")
        from graphlib import TopologicalSorter

        near_deps = {}
        near_lookup = {}
        for nc in constraints.near_constraints():
            near_deps.setdefault(nc.ref, set()).add(nc.target)
            near_lookup[nc.ref] = nc

        ts = TopologicalSorter(near_deps)
        near_order = list(ts.static_order())
        near_placed = {}
        near_success, near_fail = 0, 0

        for ref in near_order:
            if ref not in near_lookup:
                continue
            nc = near_lookup[ref]
            target_rect = state.get(nc.target)
            if target_rect is None:
                if nc.target in placed:
                    target_pos = placed[nc.target]
                else:
                    print(f"  WARNING: near-constraint target {nc.target} not placed, skipping {nc.ref}")
                    near_fail += 1
                    continue
            else:
                target_pos = (target_rect.x + target_rect.w / 2, target_rect.y + target_rect.h / 2)

            if ref not in fp_lookup:
                print(f"  WARNING: {ref} not found in board footprints")
                near_fail += 1
                continue

            fp_size = fp_sizes.get(ref, (2, 1))
            comp_height = component_heights.get(ref, 2.0)
            pos = place_near(target_pos, fp_size, nc.max_distance, state, component_height=comp_height)
            if pos is not None:
                cx, cy = pos
                fp = fp_lookup[ref]
                dx, dy = fp_offsets.get(ref, (0, 0))
                place_footprint(board, fp, cx - dx, cy - dy, 0, cfg)
                register_in_state(state, board, fp, ref, cx, cy, fp_sizes, cfg)
                register_label_in_state(state, board, fp, ref, cfg)
                near_placed[ref] = (cx, cy)
                near_success += 1
            else:
                print(f"  WARNING: could not place {ref} near {nc.target}")
                near_fail += 1

        print(f"  Placed {near_success} components, {near_fail} failed")
        placed.update(near_placed)

    # Phase 3: Legalization (sort-and-place for analytical output)
    progress.complete_step("Analytical placement")
    _render_progress("placement")
    progress.start_step("Legalization", "layout")
    print("\n=== Phase 3: Legalization ===")
    from placer.legalize import legalize_greedy, legalize, LegalizationError
    result = legalize_greedy(state)
    print(f"  Greedy: {result.total_displacement:.1f}mm displacement, ok={result.ok}")

    if not result.ok:
        # Fall back to iterative push-apart for remaining overlaps
        print("  Running iterative push-apart for remaining overlaps...")
        try:
            result2 = legalize(state,
                               max_iterations=cfg.max_legalization_iterations,
                               stall_window=cfg.legalization_stall_window)
            print(f"  Push-apart: {result2.iterations} iters, {result2.total_displacement:.1f}mm")
        except LegalizationError as e:
            print(f"  Push-apart stalled: {e}")

    # Update kipy footprint positions AND placed dict from legalized state
    for r in state.occupied:
        if r.name in fp_lookup and not getattr(r, 'fixed', False):
            cx = r.x + r.w / 2
            cy = r.y + r.h / 2
            fp = fp_lookup[r.name]
            current_angle = fp.orientation.as_degrees() if hasattr(fp.orientation, 'as_degrees') else 0
            place_footprint(board, fp, cx, cy, current_angle, cfg)
            placed[r.name] = (cx, cy)  # sync placed dict with legalized positions

    progress.complete_step("Legalization")
    _render_progress("legalization")

    # Phase 4: Label placement — take full control of ref label positions.
    progress.start_step("Label placement", "layout")
    # Build a fresh label state (body rects only, no stale label unions),
    # then place each label one at a time, registering each so subsequent
    # labels see previously-placed ones.
    print("\n=== Phase 4: Label placement ===")

    # Build a clean state with only component bodies (no label unions)
    from placer.occupied import PlacementState as _PS
    label_state = _PS(cfg.width, cfg.height, constraints.mfg())
    # Copy all non-label occupied rects (bodies, exclusions, etc.)
    for r in state.occupied:
        if not r.name.endswith("_label"):
            label_state.place(r.name, r.x, r.y, r.w, r.h, max_height=r.max_height)

    label_moved = 0
    gap = 0.3
    for ref, fp in fp_lookup.items():
        if ref not in placed:
            continue
        rf = fp.reference_field
        if not rf or not rf.text:
            continue

        # Get label size from kipy
        label_bb = get_ref_label_rect(board, fp, cfg)
        if not label_bb:
            continue
        _, _, lw, lh = label_bb

        # Component BB center
        ox, oy = placed[ref]
        dx, dy = fp_offsets.get(ref, (0, 0))
        cx, cy = ox + dx, oy + dy
        w, h = fp_sizes.get(ref, (2.0, 2.0))

        # Radial sweep: try positions at increasing distances from component center
        import math
        candidates = []
        for dist_mult in [1.0, 1.5, 2.0, 3.0]:
            for angle_deg in range(0, 360, 30):
                angle = math.radians(angle_deg)
                r = max(w, h) / 2 * dist_mult + max(lw, lh) / 2 + gap
                lx = cx + r * math.cos(angle)
                ly = cy + r * math.sin(angle)
                candidates.append((lx, ly))

        best_pos = None
        best_dist = float('inf')
        for lx, ly in candidates:
            clx = max(lw/2, min(cfg.width - lw/2, lx))
            cly = max(lh/2, min(cfg.height - lh/2, ly))
            if abs(clx - lx) + abs(cly - ly) > 5.0:
                continue

            test_x = clx - lw/2
            test_y = cly - lh/2
            if label_state.is_free(test_x, test_y, lw, lh):
                dist = ((clx - cx) ** 2 + (cly - cy) ** 2) ** 0.5
                if dist < best_dist:
                    best_dist = dist
                    best_pos = (clx, cly)

        if best_pos:
            abs_x = cfg.origin_x + best_pos[0]
            abs_y = cfg.origin_y + best_pos[1]
            rf.text.position = Vector2.from_xy_mm(abs_x, abs_y)
            board.update_items([fp])
            label_state.place(f"{ref}_label", best_pos[0] - lw/2, best_pos[1] - lh/2, lw, lh)
            label_moved += 1

    print(f"  Repositioned {label_moved} labels")
    progress.complete_step("Label placement")

    # Phase 5: Copper zones
    progress.start_step("Copper zones", "layout")
    phase_8_copper_zones(board, cfg)
    progress.complete_step("Copper zones")

    # Phase 6: Silkscreen
    progress.start_step("Silkscreen", "layout")
    phase_9_silkscreen(board, cfg, constraints, placed, state, cartouche_data)
    progress.complete_step("Silkscreen")

    # Phase 7: Verification
    progress.start_step("Verification", "layout")
    result = phase_10_verify(board, fp_lookup, fp_sizes, placed, cfg)
    progress.complete_step("Verification")

    # Save the modified PCB file
    board.save()
    _render_progress("final")
    progress.finish("done")
    print(f"\n=== Layout complete: {len(placed)} components placed ===")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

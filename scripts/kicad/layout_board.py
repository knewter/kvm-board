#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["kicad-python"]
# ///
"""Declarative PCB layout orchestrator for the KVM carrier board.

Connects to a running KiCad instance via kipy IPC API and executes the
full placement pipeline:

  1. Board outline + PlacementState init
  2. Footprint geometry scan + component heights
  3. Module header placement + register in state
  3b. Exclusion zone resolution + cartouche
  5. Edge connector placement + register in state
  6. Group placement (V2 — PlacementState bin packing)
  7. Near-constraint placement (V2 — PlacementState)
  8. Copper zone creation
  9. Silkscreen (cartouche + labels + back text)
 10. Verification

Requires: KiCad running with the KVM carrier PCB open and IPC API enabled.

Usage:
    uv run scripts/kicad/layout_board.py
"""

import os
import sys

# Ensure the scripts/kicad directory is on sys.path for local imports.
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)

from kipy import KiCad
from kipy.board_types import (
    BoardRectangle,
    BoardSegment,
    BoardLayer,
    BoardText,
    Zone,
    PolygonWithHoles,
    PolyLineNode,
)
from kipy.common_types import Vector2
from kipy.geometry import Angle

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


def get_fp_center_mm(fp, cfg):
    """Return the board-relative (x, y) center of a footprint in mm."""
    return (fp.position.x / 1e6 - cfg.origin_x, fp.position.y / 1e6 - cfg.origin_y)


def get_footprint_info(board, fp, cfg, pads_by_ref):
    """Extract FootprintInfo for edge placement from a live footprint.

    Measures pad and body extents relative to the footprint center at its
    CURRENT position and orientation. Caller must ensure the footprint is
    already rotated to its intended edge orientation before calling.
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

    # PCB Edge marker: J6 (HDMI) has a "PCB Edge" text at y=3.5 in footprint coords
    pcb_edge_y = 3.5 if ref == "J6" else None

    return FootprintInfo(
        pad_min_y=min(pad_ys),
        pad_max_y=max(pad_ys),
        bbox_min_y=bbox_min_y,
        bbox_max_y=bbox_max_y,
        pcb_edge_y=pcb_edge_y,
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
                if s.layer == BoardLayer.Value('BL_Edge_Cuts')]
    if existing:
        board.remove_items(existing)
        print(f"  Removed {len(existing)} existing Edge.Cuts shape(s)")

    rect = BoardRectangle()
    rect.layer = BoardLayer.Value('BL_Edge_Cuts')
    rect.top_left = Vector2.from_xy_mm(cfg.origin_x, cfg.origin_y)
    rect.bottom_right = Vector2.from_xy_mm(
        cfg.origin_x + cfg.width, cfg.origin_y + cfg.height)
    board.create_items([rect])
    print(f"  Board outline: {cfg.width}x{cfg.height}mm at ({cfg.origin_x}, {cfg.origin_y})")


def phase_2_read_geometry(board, fp_lookup, cfg):
    """Read footprint geometry: bounding boxes, pad positions, sizes.

    Returns:
        fp_data:    dict {ref: {"width": float, "height": float}} for zone computation
        fp_sizes:   dict {ref: (width, height)} for group placement
        pads_by_ref: dict {ref: [pad, ...]} for edge placement and verification
    """
    print("\n=== Phase 2: Reading footprint geometry ===")
    fp_data = {}
    fp_sizes = {}

    for ref, fp in fp_lookup.items():
        w, h = get_fp_size_mm(board, fp)
        fp_data[ref] = {"width": w, "height": h}
        fp_sizes[ref] = (w, h)

    pads_by_ref = match_pads_to_footprints(board, fp_lookup, cfg)

    pad_count = sum(len(v) for v in pads_by_ref.values())
    print(f"  Scanned {len(fp_lookup)} footprints, {pad_count} pads matched")
    return fp_data, fp_sizes, pads_by_ref


def _get_pad_extent_y(ref, fp_lookup, pads_by_ref, cfg, fallback=52):
    """Get pad extent above and below footprint center, with margin.

    Returns (extent_above, extent_below) in mm from center.
    """
    if pads_by_ref and ref in fp_lookup and ref in pads_by_ref and pads_by_ref[ref]:
        cy = fp_lookup[ref].position.y / 1e6 - cfg.origin_y
        pad_ys = [(p.position.y / 1e6 - cfg.origin_y) for p in pads_by_ref[ref]]
        above = cy - min(pad_ys) + 1  # 1mm margin
        below = max(pad_ys) - cy + 1
        return (above, below)
    return (fallback / 2, fallback / 2)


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
            x_outer = hw + 1  # 1mm from edge
            x_inner = x_outer + mod.spacing
            # Use pad extent (not bbox) to compute safe Y — pads may extend
            # beyond the footprint body (e.g. ESP32 2x20 headers)
            # Compute safe Y from asymmetric pad extent
            above, below = _get_pad_extent_y(h0, fp_lookup, pads_by_ref, cfg, fallback=52)
            # Y must satisfy: y - above >= 0 AND y + below <= height
            y_min = above
            y_max = cfg.height - below
            y = (y_min + y_max) / 2  # center in available range
            y = max(y_min, min(y_max, y))
        elif mod.edge == "right":
            x_outer = cfg.width - hw - 1
            x_inner = x_outer - mod.spacing
            above, below = _get_pad_extent_y(h0, fp_lookup, pads_by_ref, cfg, fallback=34)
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


def phase_4_zones(cfg, constraints, fp_data):
    """Compute named placement zones."""
    print("\n=== Phase 4: Zone computation ===")
    zones = compute_zones(cfg, constraints, fp_data)
    for name, z in zones.items():
        print(f"  {name}: ({z.x1:.1f}, {z.y1:.1f}) → ({z.x2:.1f}, {z.y2:.1f})"
              f"  [{z.width:.1f}x{z.height:.1f}mm]")
    return zones


def phase_5_edge_connectors(board, fp_lookup, constraints, cfg, pads_by_ref):
    """Place edge connectors using geometry-aware positioning.

    Auto-distributes connectors along each edge with even spacing.
    Declaration order determines left-to-right (or top-to-bottom) order.

    Returns a dict of {ref: (x, y)} for placed connectors.
    """
    print("\n=== Phase 5: Edge connectors ===")
    placed = {}

    # Group edges by side
    by_side: dict[str, list] = {}
    for ec in constraints.edges():
        by_side.setdefault(ec.side, []).append(ec)

    exclusions = list(constraints.exclusions())

    for side, edges in by_side.items():
        # Determine the axis length for distribution
        if side in ("top", "bottom"):
            axis_length = cfg.width
            # Reduce available length by exclusion zones on this edge
            for ex in exclusions:
                if side == "bottom" and ex.y2 >= cfg.height - 5:
                    # Exclusion zone touches bottom edge — reduce available width
                    axis_length = min(axis_length, ex.x1)
                elif side == "top" and ex.y1 <= 5:
                    axis_length = min(axis_length, ex.x1)
        else:
            axis_length = cfg.height

        # Get widths along the edge for each connector
        widths = []
        for ec in edges:
            if ec.ref in fp_lookup and ec.ref in pads_by_ref:
                fp = fp_lookup[ec.ref]
                bb = board.get_item_bounding_box(fp)
                if side in ("top", "bottom"):
                    widths.append(bb.size.x / 1e6)
                else:
                    widths.append(bb.size.y / 1e6)
            else:
                widths.append(15.0)  # fallback

        # Distribute positions evenly along the edge
        total_width = sum(widths)
        margin = 2.0  # mm from board corners
        available = axis_length - 2 * margin
        if total_width < available:
            # Spread evenly with equal gaps
            gap = (available - total_width) / (len(edges) + 1)
            positions_along = []
            cursor = margin + gap
            for w in widths:
                positions_along.append(cursor + w / 2)
                cursor += w + gap
        else:
            # Pack tightly from the left/top
            cursor = margin
            positions_along = []
            for w in widths:
                positions_along.append(cursor + w / 2)
                cursor += w + 2.0

        # Place each connector using geometry-aware positioning
        for i, ec in enumerate(edges):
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
            fp_info = get_footprint_info(board, fp, cfg, pads_by_ref_new)

            # Step 4: Compute Y position from pad extent
            PAD_MARGIN = 0.5  # mm inside board edge
            if side == "top":
                # pads extend pad_min_y above center (negative = above)
                # We want: center_y + pad_min_y = PAD_MARGIN
                y = -fp_info.pad_min_y + PAD_MARGIN
                # If PCB Edge marker exists, use it instead
                if ec.align == "pcb_edge_marker" and fp_info.pcb_edge_y is not None:
                    y = fp_info.pcb_edge_y
                elif ec.align == "flush":
                    # Body fully inside
                    y = -fp_info.bbox_min_y + PAD_MARGIN
            elif side == "bottom":
                y = cfg.height - fp_info.pad_max_y - PAD_MARGIN
                if ec.align == "flush":
                    y = cfg.height - fp_info.bbox_max_y - PAD_MARGIN
            else:
                y = temp_y  # left/right not yet implemented

            # Step 5: X position — use explicit or auto-distributed
            if ec.position is not None:
                x = ec.position
            else:
                x = positions_along[i]

            # Step 6: Final placement
            place_footprint(board, fp, x, y, rotation, cfg)
            placed[ec.ref] = (x, y)
            print(f"  {ec.ref} ({ec.label}) → ({x:.1f}, {y:.1f}) rot={rotation:.0f}°"
                  f"  [{ec.side}/{ec.align}] pad_above={-fp_info.pad_min_y:.1f}mm body_above={-fp_info.bbox_min_y:.1f}mm")

    return placed


def phase_6_groups(board, fp_lookup, constraints, zones, fp_sizes, cfg):
    """Place component groups into their assigned zones.

    When multiple groups target the same zone, the zone is subdivided
    vertically so each group gets its own slice.

    Returns a dict of {ref: (x, y)} for all group-placed components.
    """
    print("\n=== Phase 6: Group placement ===")
    placed = {}

    # Group the groups by zone to handle subdivision
    from collections import defaultdict
    groups_by_zone = defaultdict(list)
    for grp in constraints.groups():
        groups_by_zone[grp.zone].append(grp)

    for zone_name, zone_groups in groups_by_zone.items():
        if zone_name not in zones:
            print(f"  WARNING: Zone '{zone_name}' not found, skipping {len(zone_groups)} group(s)")
            continue

        base_zone = zones[zone_name]

        # Subdivide zone vertically among groups
        n_groups = len(zone_groups)
        slice_height = base_zone.height / n_groups

        for idx, grp in enumerate(zone_groups):
            # Create a sub-zone for this group
            from placer.zones import PlacementZone
            sub_zone = PlacementZone(
                name=f"{zone_name}:{grp.name}",
                x1=base_zone.x1,
                y1=base_zone.y1 + idx * slice_height,
                x2=base_zone.x2,
                y2=base_zone.y1 + (idx + 1) * slice_height,
            )

            # Filter to refs that exist in the board
            valid_refs = [r for r in grp.refs if r in fp_lookup]
            missing = set(grp.refs) - set(valid_refs)
            if missing:
                print(f"  WARNING: Group '{grp.name}' missing refs: {missing}")

            group_sizes = {}
            for r in valid_refs:
                group_sizes[r] = fp_sizes.get(r, (2.0, 2.0))

            try:
                positions = place_group(
                    refs=valid_refs,
                    zone=sub_zone,
                    fp_sizes=group_sizes,
                    stack=grp.stack,
                    spacing=grp.spacing,
                )
            except ValueError as e:
                print(f"  ERROR placing group '{grp.name}': {e}")
                continue

            for ref, (x, y) in positions.items():
                if ref in fp_lookup:
                    place_footprint(board, fp_lookup[ref], x, y, 0, cfg)
                    placed[ref] = (x, y)

            print(f"  Group '{grp.name}' → {len(positions)} components in zone '{zone_name}'"
              f"  [{grp.stack}, spacing={grp.spacing}mm]")

    return placed


def phase_7_near(board, fp_lookup, constraints, fp_sizes, placed, cfg):
    """Place near-constraint components close to their targets.

    Returns a dict of {ref: (x, y)} for newly placed components.
    """
    print("\n=== Phase 7: Near-constraint placement ===")
    near_placed = {}

    # Build occupied rectangles from all currently placed components
    # Format: (top_left_x, top_left_y, width, height)
    occupied = []
    for ref, (cx, cy) in placed.items():
        if ref in fp_sizes:
            w, h = fp_sizes[ref]
        else:
            w, h = 2.0, 2.0
        occupied.append((cx - w / 2, cy - h / 2, w, h))

    success = 0
    fail = 0
    for nc in constraints.near_constraints():
        if nc.ref not in fp_lookup:
            print(f"  WARNING: {nc.ref} not found in board footprints")
            continue

        if nc.target not in placed:
            print(f"  WARNING: Target {nc.target} for {nc.ref} has no known position")
            continue

        target_pos = placed[nc.target]
        fp_size = fp_sizes.get(nc.ref, (2.0, 2.0))

        result = place_near(
            target_pos=target_pos,
            fp_size=fp_size,
            max_distance=nc.max_distance,
            occupied=occupied,
        )

        if result is not None:
            x, y = result
            place_footprint(board, fp_lookup[nc.ref], x, y, 0, cfg)
            placed[nc.ref] = (x, y)
            near_placed[nc.ref] = (x, y)
            # Add to occupied list for subsequent near placements
            w, h = fp_size
            occupied.append((x - w / 2, y - h / 2, w, h))
            success += 1
        else:
            print(f"  FAILED: Could not place {nc.ref} near {nc.target}"
                  f" within {nc.max_distance}mm")
            fail += 1

    print(f"  Placed {success} components, {fail} failed")
    return near_placed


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
        z = Zone()
        z.net = net
        z.layers = [BoardLayer.Value(layer_name)]
        outline = PolygonWithHoles()
        for x, y in corners:
            outline.outline.append(PolyLineNode.from_xy(int(x * 1e6), int(y * 1e6)))
        z.outline = outline
        board.create_items([z])
        print(f"  Created {label} zone on {layer_name}")

    # Layer mapping from stackup config
    stackup = cfg.stackup
    for layer_name, layer_cfg in stackup.items():
        kicad_layer = "BL_" + layer_name.replace(".", "_")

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

    silk_layers = (
        BoardLayer.Value('BL_F_SilkS'),
        BoardLayer.Value('BL_B_SilkS'),
    )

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

    def create_text(text, x, y, size_mm, bold=False, layer='BL_F_SilkS',
                    h_align=None, v_align=None):
        t = BoardText()
        t.layer = BoardLayer.Value(layer)
        t.position = Vector2.from_xy_mm(cfg.origin_x + x, cfg.origin_y + y)
        t.value = text
        t.attributes.size = Vector2.from_xy_mm(size_mm, size_mm)
        t.attributes.stroke_width = int(size_mm * 0.15 * 1e6)
        t.attributes.bold = bold
        t.attributes.font_name = theme.get("font", "JetBrains Mono")
        if h_align is not None:
            t.attributes.horizontal_alignment = h_align
        if v_align is not None:
            t.attributes.vertical_alignment = v_align
        board.create_items([t])

    # Helper: create a silkscreen line segment
    def create_line(x1, y1, x2, y2, width_mm, layer='BL_F_SilkS'):
        s = BoardSegment()
        s.layer = BoardLayer.Value(layer)
        s.start = Vector2.from_xy_mm(cfg.origin_x + x1, cfg.origin_y + y1)
        s.end = Vector2.from_xy_mm(cfg.origin_x + x2, cfg.origin_y + y2)
        s.attributes.stroke_width = int(width_mm * 1e6)
        board.create_items([s])

    # --- Cartouche ---
    if cartouche_data is None:
        # Fallback: compute cartouche if not pre-computed
        cart_width = 45
        cart_height = 20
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
                    bold=item.get("bold", False), layer='BL_B_SilkS')
    print(f"  Back silkscreen: {len(back_items)} items")


def phase_10_verify(board, fp_lookup, fp_sizes, placed, cfg):
    """Collect pad positions and run verification checks."""
    print("\n=== Phase 10: Verification ===")

    # Collect all pad positions in board-relative coordinates
    all_pads_raw = board.get_pads()
    pads = []
    for p in all_pads_raw:
        px = p.position.x / 1e6 - cfg.origin_x
        py = p.position.y / 1e6 - cfg.origin_y
        # Try to find the owning footprint reference
        ref = "?"
        for r, fp in fp_lookup.items():
            bb = board.get_item_bounding_box(fp)
            tol = 0.5e6
            if (bb.pos.x - tol <= p.position.x <= bb.pos.x + bb.size.x + tol and
                    bb.pos.y - tol <= p.position.y <= bb.pos.y + bb.size.y + tol):
                ref = r
                break
        pads.append({"ref": ref, "x": px, "y": py})

    # Collect placed component bounding boxes
    placed_items = []
    for ref, (cx, cy) in placed.items():
        w, h = fp_sizes.get(ref, (2.0, 2.0))
        placed_items.append({"ref": ref, "x": cx, "y": cy, "w": w, "h": h})

    board_dims = {"width": cfg.width, "height": cfg.height}
    result = verify_placement(pads, placed_items, board_dims)

    if result["pad_violations"]:
        print(f"  PAD VIOLATIONS ({len(result['pad_violations'])}):")
        for v in result["pad_violations"][:20]:
            print(f"    {v}")
        if len(result["pad_violations"]) > 20:
            print(f"    ... and {len(result['pad_violations']) - 20} more")

    if result["overlaps"]:
        print(f"  OVERLAPS ({len(result['overlaps'])}):")
        for v in result["overlaps"][:20]:
            print(f"    {v}")
        if len(result["overlaps"]) > 20:
            print(f"    ... and {len(result['overlaps']) - 20} more")

    if result["ok"]:
        print("  ALL CHECKS PASSED")
    else:
        total = len(result["pad_violations"]) + len(result["overlaps"])
        print(f"  {total} total violation(s)")

    return result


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

    # Connect to KiCad (GUI must be running with the PCB open)
    try:
        # KiCad 10: find API socket in /tmp/kicad/ and connect directly
        import glob
        sockets = glob.glob("/tmp/kicad/api*.sock")
        if sockets:
            from kipy.client import KiCadClient
            client = KiCadClient(
                socket_path=f"ipc://{sockets[0]}",
                client_name="layout_board",
                kicad_token="",
                timeout_ms=10000,
            )
            kicad = KiCad.from_client(client)
        else:
            kicad = KiCad()
        board = kicad.get_board()
    except Exception as e:
        print(f"ERROR: Could not connect to KiCad: {e}")
        print()
        print("The layout script requires KiCad pcbnew running with the board open.")
        print("Start it with:")
        print()
        print("  pcbnew hardware/kvm-carrier.kicad_pcb")
        print()
        print("Then re-run:")
        print()
        print("  mise run kicad:layout")
        print()
        return 1
    fp_lookup = build_fp_lookup(board)
    print(f"Connected to KiCad. {len(fp_lookup)} footprints found.")

    # Phase 1: Board outline
    phase_1_board_outline(board, cfg)

    # Construct PlacementState for V2 occupied-rectangle tracking
    state = PlacementState(cfg.width, cfg.height, constraints.mfg())

    # Phase 2: Read footprint geometry
    fp_data, fp_sizes, pads_by_ref = phase_2_read_geometry(board, fp_lookup, cfg)

    # Build component height estimates for clearance filtering
    component_heights = {}
    for ref in fp_lookup:
        component_heights[ref] = get_component_height(ref, str(fp_lookup[ref]))

    # Phase 3: Module headers
    placed = phase_3_modules(board, fp_lookup, constraints, cfg, pads_by_ref)

    # Register module headers and bodies in PlacementState
    for mod in constraints.modules():
        for href in mod.headers:
            if href in placed and href in fp_lookup:
                w, h = fp_sizes.get(href, (2.0, 2.0))
                cx, cy = placed[href]
                state.place(href, cx - w/2, cy - h/2, w, h)
        # Register module body as roofed space
        h0, h1 = mod.headers
        r0, r1 = state.get(h0), state.get(h1)
        if r0 and r1:
            left = r0 if r0.x < r1.x else r1
            right = r1 if r0.x < r1.x else r0
            body_x = left.x + left.w
            body_y = min(left.y, right.y)
            body_w = right.x - body_x
            body_h = max(left.y + left.h, right.y + right.h) - body_y
            if body_w > 0 and body_h > 0:
                state.place(f"{mod.name}_body", body_x, body_y, body_w, body_h,
                            max_height=mod.body_clearance)

    # Phase 3b: Resolve anchored exclusions and register all exclusions in state
    placed_positions = {ref: placed[ref] for ref in placed}
    resolved = resolve_exclusions(list(constraints.anchored_exclusions()), cfg, placed_positions)
    for ez in list(constraints.exclusions()) + resolved:
        state.place(ez.name, ez.x1, ez.y1, ez.x2 - ez.x1, ez.y2 - ez.y1)
        print(f"  Exclusion '{ez.name}': ({ez.x1:.1f},{ez.y1:.1f})-({ez.x2:.1f},{ez.y2:.1f})")

    # Compute cartouche from exclusion bounds (if a cartouche exclusion exists)
    cart_rect = state.get("cartouche")
    if cart_rect:
        cart_clear_zone = {"x1": cart_rect.x, "y1": cart_rect.y,
                           "x2": cart_rect.x + cart_rect.w, "y2": cart_rect.y + cart_rect.h}
    else:
        # Fallback: hardcoded cartouche position
        cart_width, cart_height = 45, 20
        cart_clear_zone = {"x1": cfg.width - cart_width - 1, "y1": cfg.height - cart_height - 1,
                           "x2": cfg.width - 1, "y2": cfg.height - 1}
    cartouche_data = compute_cartouche(cfg.theme, cart_clear_zone)

    # Phase 5: Edge connectors
    edge_placed = phase_5_edge_connectors(board, fp_lookup, constraints, cfg, pads_by_ref)
    placed.update(edge_placed)

    # Register edge connectors in PlacementState
    for ref, (cx, cy) in edge_placed.items():
        if ref in fp_sizes:
            w, h = fp_sizes[ref]
            state.place(ref, cx - w/2, cy - h/2, w, h)

    # Phase 6: Groups (V2 — uses PlacementState bin packing)
    print("\n=== Phase 6: Group placement ===")
    group_placed = {}
    for grp in constraints.groups():
        try:
            result = place_group(grp, state, fp_sizes, constraints, cfg, component_heights)
            for ref, cx, cy, rotation in result:
                if ref in fp_lookup:
                    place_footprint(board, fp_lookup[ref], cx, cy, rotation, cfg)
                    group_placed[ref] = (cx, cy)
            print(f"  Group '{grp.name}' → {len(result)} components [{grp.stack}, spacing={grp.spacing}mm]")
        except Exception as e:
            print(f"  WARNING: Could not place group '{grp.name}': {e}")
    placed.update(group_placed)

    # Phase 7: Near constraints (V2 — uses PlacementState)
    print("\n=== Phase 7: Near-constraint placement ===")
    near_placed = {}
    success, fail = 0, 0
    for nc in constraints.near_constraints():
        if nc.target not in placed:
            print(f"  WARNING: Near target '{nc.target}' not placed, skipping {nc.ref}")
            fail += 1
            continue
        if nc.ref not in fp_lookup:
            continue
        target_pos = placed[nc.target]
        fp_size = fp_sizes.get(nc.ref, (2.0, 2.0))
        ch = component_heights.get(nc.ref, 2.0)
        pos = place_near(target_pos, fp_size, nc.max_distance, state, component_height=ch)
        if pos:
            place_footprint(board, fp_lookup[nc.ref], pos[0], pos[1], 0, cfg)
            near_placed[nc.ref] = pos
            w, h = fp_size
            state.place(nc.ref, pos[0] - w/2, pos[1] - h/2, w, h)
            success += 1
        else:
            print(f"  WARNING: Could not place {nc.ref} near {nc.target}")
            fail += 1
    print(f"  Placed {success} components, {fail} failed")
    placed.update(near_placed)

    # Phase 8: Copper zones
    phase_8_copper_zones(board, cfg)

    # Phase 9: Silkscreen
    phase_9_silkscreen(board, cfg, constraints, placed, state, cartouche_data)

    # Phase 10: Verification
    result = phase_10_verify(board, fp_lookup, fp_sizes, placed, cfg)

    print(f"\n=== Layout complete: {len(placed)} components placed ===")
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

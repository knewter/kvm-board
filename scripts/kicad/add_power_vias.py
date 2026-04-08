#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Add GND stitching vias and power plane via drops to a PCB.

1. GND stitching vias: 5mm grid across the board, connecting F.Cu↔In1.Cu↔B.Cu
2. Power via drops: at each +3V3/+1V2/+2V5 SMD pad, add a via to the power plane

Usage:
    python add_power_vias.py hardware/kvm-carrier-routed.kicad_pcb
"""
from __future__ import annotations

import math
import os
import sys
import uuid

# Add parent paths for imports
_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _DIR)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(_DIR)), ".tools", "KiCadRoutingTools"))

from kicad_parser import parse_kicad_pcb


def _via_sexpr(x, y, size, drill, layers, net_id):
    uid = str(uuid.uuid4())
    layer_str = '" "'.join(layers)
    return f'''\t(via
\t\t(at {x:.6f} {y:.6f})
\t\t(size {size})
\t\t(drill {drill})
\t\t(layers "{layer_str}")
\t\t(net {net_id})
\t\t(uuid "{uid}")
\t)'''


def _point_to_seg_dist(px, py, sx, sy, ex, ey):
    dx, dy = ex - sx, ey - sy
    l2 = dx*dx + dy*dy
    if l2 < 1e-12:
        return math.sqrt((px-sx)**2 + (py-sy)**2)
    t = max(0, min(1, ((px-sx)*dx + (py-sy)*dy) / l2))
    return math.sqrt((px-sx-t*dx)**2 + (py-sy-t*dy)**2)


def add_gnd_stitching_vias(pcb, content, grid_mm=5.0, via_size=0.4, via_drill=0.2):
    """Add GND stitching vias on a grid across the board."""
    # Find GND net ID
    gnd_id = None
    for nid, net in pcb.nets.items():
        if net.name == "GND":
            gnd_id = nid
            break
    if gnd_id is None:
        print("  WARNING: GND net not found")
        return content, 0

    # Find board bounds from Edge.Cuts
    edge_xs = []
    edge_ys = []
    for seg in pcb.segments:
        if hasattr(seg, 'layer') and 'Edge' in str(getattr(seg, 'layer', '')):
            edge_xs.extend([seg.start_x, seg.end_x])
            edge_ys.extend([seg.start_y, seg.end_y])

    # Fallback: use pad positions to estimate board area
    if not edge_xs:
        all_xs = [p.global_x for pads in pcb.pads_by_net.values() for p in pads]
        all_ys = [p.global_y for pads in pcb.pads_by_net.values() for p in pads]
        if all_xs:
            edge_xs = [min(all_xs) - 5, max(all_xs) + 5]
            edge_ys = [min(all_ys) - 5, max(all_ys) + 5]

    if not edge_xs:
        print("  WARNING: Can't determine board bounds")
        return content, 0

    min_x, max_x = min(edge_xs), max(edge_xs)
    min_y, max_y = min(edge_ys), max(edge_ys)

    # Build obstacle map: existing pads, vias, segments
    obstacles = []  # (x, y, radius)
    for nid, pads in pcb.pads_by_net.items():
        for p in pads:
            r = max(p.size_x, p.size_y) / 2
            obstacles.append((p.global_x, p.global_y, r))
    for v in pcb.vias:
        obstacles.append((v.x, v.y, v.size / 2))

    # Conservative clearance: via pad radius + DRC clearance + manufacturing tolerance.
    min_clearance = via_size / 2 + 0.3  # via radius + clearance + grid_step tolerance

    # Generate grid positions
    vias_added = []
    x = min_x + grid_mm / 2
    while x < max_x:
        y = min_y + grid_mm / 2
        while y < max_y:
            # Check clearance from all obstacles
            clear = True
            for ox, oy, orad in obstacles:
                dist = math.sqrt((x - ox)**2 + (y - oy)**2)
                if dist < orad + min_clearance:
                    clear = False
                    break

            # Also check against traces
            if clear:
                for seg in pcb.segments:
                    dist = _point_to_seg_dist(x, y, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
                    if dist < seg.width / 2 + min_clearance:
                        clear = False
                        break

            if clear:
                vias_added.append(_via_sexpr(x, y, via_size, via_drill, ["F.Cu", "B.Cu"], gnd_id))
                # Add the via as an obstacle for subsequent checks
                obstacles.append((x, y, via_size / 2))

            y += grid_mm
        x += grid_mm

    if vias_added:
        via_text = "\n".join(vias_added)
        last_paren = content.rfind(")")
        content = content[:last_paren] + "\n" + via_text + "\n" + content[last_paren:]

    print(f"  GND stitching: added {len(vias_added)} vias on {grid_mm}mm grid")
    return content, len(vias_added)


def add_power_plane_vias(pcb, content, via_size=0.4, via_drill=0.2):
    """Add vias at power pads to connect them to their power plane.

    +3V3 pads → via to In2.Cu (+3V3 plane)
    +1V2 pads → via to In1.Cu (+1V2 region)
    +2V5 pads → via to nearest power plane
    """
    # Power net → plane layer mapping
    power_planes = {
        "+3V3": "In3.Cu",   # 6-layer: power plane on In3.Cu
        "+1V2": "In3.Cu",
        "+2V5": "In3.Cu",
        "+1V8": "In3.Cu",
        "+5V": "In3.Cu",
    }

    # Build obstacle map
    obstacles = []
    for nid, pads in pcb.pads_by_net.items():
        for p in pads:
            obstacles.append((p.global_x, p.global_y, max(p.size_x, p.size_y) / 2))
    for v in pcb.vias:
        obstacles.append((v.x, v.y, v.size / 2))

    min_clearance = via_size / 2 + 0.2

    vias_added = []
    for net_name, plane_layer in power_planes.items():
        net_id = None
        for nid, net in pcb.nets.items():
            if net.name == net_name:
                net_id = nid
                break
        if net_id is None:
            continue

        pads = pcb.pads_by_net.get(net_id, [])
        for pad in pads:
            # Skip PTH pads — they already connect all layers
            if pad.drill > 0:
                continue
            # Skip BGA pads — the BGA fanout already provides via-in-pad.
            # Placing additional vias near BGA pads causes shorts with escape traces.
            comp_ref = getattr(pad, 'component_ref', '') or ''
            fp = pcb.footprints.get(comp_ref)
            if fp and 'BGA' in (getattr(fp, 'footprint_name', '') or '').upper():
                continue

            # Find a clear position near the pad for the via
            # Radial sweep: 24 angles at 3 distances (0, 1mm, 2mm, 3mm)
            px, py = pad.global_x, pad.global_y
            placed = False

            def _is_clear(vx, vy):
                for ox, oy, orad in obstacles:
                    if abs(vx - ox) < 0.01 and abs(vy - oy) < 0.01:
                        continue
                    if math.sqrt((vx - ox)**2 + (vy - oy)**2) < orad + min_clearance:
                        return False
                for seg in pcb.segments:
                    if seg.net_id == net_id:
                        continue
                    if _point_to_seg_dist(vx, vy, seg.start_x, seg.start_y,
                                          seg.end_x, seg.end_y) < seg.width / 2 + min_clearance:
                        return False
                return True

            # Never place via at exact pad center (causes holes_co_located).
            # Start with radial sweep at small offsets.
                trace_width = 0.3
                min_trace_cl = trace_width / 2 + 0.15

                def _trace_segment_clear(x1, y1, x2, y2):
                    """Check if a trace segment is clear of all obstacles."""
                    for seg in pcb.segments:
                        if seg.net_id == net_id:
                            continue
                        if _point_to_seg_dist(seg.start_x, seg.start_y, x1, y1, x2, y2) < seg.width / 2 + min_trace_cl:
                            return False
                        if _point_to_seg_dist(seg.end_x, seg.end_y, x1, y1, x2, y2) < seg.width / 2 + min_trace_cl:
                            return False
                    for ox, oy, orad in obstacles:
                        if abs(ox - px) < 0.01 and abs(oy - py) < 0.01:
                            continue
                        if _point_to_seg_dist(ox, oy, x1, y1, x2, y2) < orad + min_trace_cl:
                            return False
                    return True

                def _make_trace(x1, y1, x2, y2):
                    uid = str(uuid.uuid4())
                    return (f'\t(segment (start {x1:.6f} {y1:.6f}) '
                            f'(end {x2:.6f} {y2:.6f}) '
                            f'(width {trace_width}) (layer "F.Cu") '
                            f'(net {net_id}) (uuid "{uid}"))')

                for radius in [0.5, 1.0, 1.5, 2.0, 3.0]:
                    for angle_deg in range(0, 360, 15):
                        angle = math.radians(angle_deg)
                        vx = px + radius * math.cos(angle)
                        vy = py + radius * math.sin(angle)
                        if not _is_clear(vx, vy):
                            continue

                        # Try straight line first
                        if _trace_segment_clear(px, py, vx, vy):
                            vias_added.append(_via_sexpr(vx, vy, via_size, via_drill,
                                                         ["F.Cu", plane_layer], net_id))
                            obstacles.append((vx, vy, via_size / 2))
                            if radius > 0.1:
                                vias_added.append(_make_trace(px, py, vx, vy))
                            placed = True
                            break

                        # Try L-shaped path: horizontal then vertical
                        mid1 = (vx, py)  # horizontal first
                        if (_is_clear(mid1[0], mid1[1]) and
                            _trace_segment_clear(px, py, mid1[0], mid1[1]) and
                            _trace_segment_clear(mid1[0], mid1[1], vx, vy)):
                            vias_added.append(_via_sexpr(vx, vy, via_size, via_drill,
                                                         ["F.Cu", plane_layer], net_id))
                            obstacles.append((vx, vy, via_size / 2))
                            vias_added.append(_make_trace(px, py, mid1[0], mid1[1]))
                            vias_added.append(_make_trace(mid1[0], mid1[1], vx, vy))
                            placed = True
                            break

                        # Try L-shaped path: vertical then horizontal
                        mid2 = (px, vy)
                        if (_is_clear(mid2[0], mid2[1]) and
                            _trace_segment_clear(px, py, mid2[0], mid2[1]) and
                            _trace_segment_clear(mid2[0], mid2[1], vx, vy)):
                            vias_added.append(_via_sexpr(vx, vy, via_size, via_drill,
                                                         ["F.Cu", plane_layer], net_id))
                            obstacles.append((vx, vy, via_size / 2))
                            vias_added.append(_make_trace(px, py, mid2[0], mid2[1]))
                            vias_added.append(_make_trace(mid2[0], mid2[1], vx, vy))
                            placed = True
                            break

                    if placed:
                        break

    if vias_added:
        via_text = "\n".join(vias_added)
        last_paren = content.rfind(")")
        content = content[:last_paren] + "\n" + via_text + "\n" + content[last_paren:]

    print(f"  Power plane vias: added {len(vias_added)} vias for power pads")
    return content, len(vias_added)


def add_adaptive_gnd_stitching(pcb, content, drc_path=None, via_size=0.4, via_drill=0.2):
    """Add GND stitching vias at DRC-reported disconnection points.

    Parses unconnected GND items from DRC JSON, places vias at the midpoint
    between each disconnected pair. This targets the specific disconnect
    locations instead of using a fixed grid.
    """
    import json

    if drc_path is None or not os.path.exists(drc_path):
        return content, 0

    with open(drc_path) as f:
        drc = json.load(f)

    # Find GND net ID
    gnd_id = None
    for nid, net in pcb.nets.items():
        if net.name == "GND":
            gnd_id = nid
            break
    if gnd_id is None:
        return content, 0

    # Parse GND unconnected items — each has two position items
    import re
    gnd_disconnects = []
    for item in drc.get("unconnected_items", []):
        items = item.get("items", [])
        if len(items) < 2:
            continue
        # Check if this is a GND item
        is_gnd = False
        for sub in items:
            desc = sub.get("description", "")
            if "[GND]" in desc:
                is_gnd = True
                break
        if not is_gnd:
            continue
        pos_a = items[0].get("pos", {})
        pos_b = items[1].get("pos", {})
        xa, ya = pos_a.get("x"), pos_a.get("y")
        xb, yb = pos_b.get("x"), pos_b.get("y")
        if xa is not None and ya is not None and xb is not None and yb is not None:
            gnd_disconnects.append((float(xa), float(ya), float(xb), float(yb)))

    if not gnd_disconnects:
        return content, 0

    # Build obstacle map
    obstacles = []
    for nid, pads in pcb.pads_by_net.items():
        for p in pads:
            r = max(p.size_x, p.size_y) / 2
            obstacles.append((p.global_x, p.global_y, r))
    for v in pcb.vias:
        obstacles.append((v.x, v.y, v.size / 2))

    min_clearance = via_size / 2 + 0.2

    def _can_place(x, y):
        for ox, oy, orad in obstacles:
            if math.sqrt((x - ox)**2 + (y - oy)**2) < orad + min_clearance:
                return False
        for seg in pcb.segments:
            dist = _point_to_seg_dist(x, y, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
            if dist < seg.width / 2 + min_clearance:
                return False
        return True

    vias_added = []
    for xa, ya, xb, yb in gnd_disconnects:
        # Try midpoint first
        mx, my = (xa + xb) / 2, (ya + yb) / 2
        placed = False
        if _can_place(mx, my):
            vias_added.append(_via_sexpr(mx, my, via_size, via_drill, ["F.Cu", "B.Cu"], gnd_id))
            obstacles.append((mx, my, via_size / 2))
            placed = True
        else:
            # Try offsets around midpoint in a spiral pattern
            for r in [1.0, 2.0, 3.0]:
                for angle_deg in range(0, 360, 45):
                    angle = math.radians(angle_deg)
                    vx = mx + r * math.cos(angle)
                    vy = my + r * math.sin(angle)
                    if _can_place(vx, vy):
                        vias_added.append(_via_sexpr(vx, vy, via_size, via_drill, ["F.Cu", "B.Cu"], gnd_id))
                        obstacles.append((vx, vy, via_size / 2))
                        placed = True
                        break
                if placed:
                    break

    if vias_added:
        via_text = "\n".join(vias_added)
        last_paren = content.rfind(")")
        content = content[:last_paren] + "\n" + via_text + "\n" + content[last_paren:]

    print(f"  Adaptive GND stitching: {len(vias_added)}/{len(gnd_disconnects)} disconnect points bridged")
    return content, len(vias_added)


def add_gnd_pad_vias(pcb, content, via_size=0.4, via_drill=0.2):
    """Add a via next to every GND SMD pad, connecting F.Cu to In1.Cu (GND plane).

    This is the PRIMARY GND connection method — each pad gets its own via to
    the dedicated GND plane. The stitching grid is supplementary.

    Uses smaller vias (0.3mm) than power vias to fit in tight spaces near pads.
    """
    # Find GND net ID
    gnd_id = None
    for nid, net in pcb.nets.items():
        if net.name == "GND":
            gnd_id = nid
            break
    if gnd_id is None:
        print("  GND pad vias: GND net not found")
        return content, 0

    # Build obstacle map
    obstacles = []
    for nid, pads in pcb.pads_by_net.items():
        for p in pads:
            obstacles.append((p.global_x, p.global_y, max(p.size_x, p.size_y) / 2))
    for v in pcb.vias:
        obstacles.append((v.x, v.y, v.size / 2))

    min_clearance = via_size / 2 + 0.3  # via radius + clearance + grid_step tolerance

    def _is_clear(vx, vy):
        for ox, oy, orad in obstacles:
            if abs(vx - ox) < 0.01 and abs(vy - oy) < 0.01:
                continue
            if math.sqrt((vx - ox)**2 + (vy - oy)**2) < orad + min_clearance:
                return False
        # Also check against routed traces — vias landing on traces cause shorts.
        for seg in pcb.segments:
            dist = _point_to_seg_dist(vx, vy, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
            if dist < seg.width / 2 + min_clearance:
                return False
        return True

    vias_added = []
    gnd_pads = pcb.pads_by_net.get(gnd_id, [])
    for pad in gnd_pads:
        if pad.drill > 0:
            continue  # PTH already connects all layers

        px, py = pad.global_x, pad.global_y

        # Never place via at exact pad center (causes holes_co_located DRC violation).
        # Always offset slightly. Start with small offsets near the pad.
        placed = False
        for radius in [0.3, 0.5, 0.7, 1.0]:
            for angle_deg in range(0, 360, 30):
                angle = math.radians(angle_deg)
                vx = px + radius * math.cos(angle)
                vy = py + radius * math.sin(angle)
                if _is_clear(vx, vy):
                    vias_added.append(_via_sexpr(vx, vy, via_size, via_drill, ["F.Cu", "In2.Cu"], gnd_id))
                    obstacles.append((vx, vy, via_size / 2))
                    placed = True
                    break
            if placed:
                break

    if vias_added:
        via_text = "\n".join(vias_added)
        last_paren = content.rfind(")")
        content = content[:last_paren] + "\n" + via_text + "\n" + content[last_paren:]

    print(f"  GND pad vias: added {len(vias_added)} vias for {len(gnd_pads)} GND pads")
    return content, len(vias_added)


def main():
    if len(sys.argv) < 2:
        print("Usage: add_power_vias.py <pcb_file> [--drc <drc_json>]")
        sys.exit(1)

    pcb_path = sys.argv[1]
    drc_path = None
    if "--drc" in sys.argv:
        idx = sys.argv.index("--drc")
        if idx + 1 < len(sys.argv):
            drc_path = sys.argv[idx + 1]

    pcb = parse_kicad_pcb(pcb_path)

    with open(pcb_path) as f:
        content = f.read()

    content, gnd_pad_count = add_gnd_pad_vias(pcb, content)

    # Re-parse after GND pad vias so subsequent steps see them as obstacles
    with open(pcb_path, "w") as f:
        f.write(content)
    pcb = parse_kicad_pcb(pcb_path)
    with open(pcb_path) as f:
        content = f.read()

    # GND stitching grid: 15mm spacing to connect zone fills to GND plane
    content, gnd_count = add_gnd_stitching_vias(pcb, content, grid_mm=15.0)

    # Re-parse again so power vias see stitching vias
    with open(pcb_path, "w") as f:
        f.write(content)
    pcb = parse_kicad_pcb(pcb_path)
    with open(pcb_path) as f:
        content = f.read()

    content, power_count = add_power_plane_vias(pcb, content)

    # Adaptive GND stitching from DRC results
    if drc_path:
        # Re-parse so adaptive step sees all prior vias
        with open(pcb_path, "w") as f:
            f.write(content)
        pcb = parse_kicad_pcb(pcb_path)
        with open(pcb_path) as f:
            content = f.read()
        content, adaptive_count = add_adaptive_gnd_stitching(pcb, content, drc_path)
    else:
        adaptive_count = 0

    with open(pcb_path, "w") as f:
        f.write(content)

    total = gnd_pad_count + gnd_count + power_count + adaptive_count
    print(f"  Total: {total} vias added to {pcb_path}")


if __name__ == "__main__":
    main()


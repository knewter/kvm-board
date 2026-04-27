#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Auto-orient connector footprints so the cable-mating face points off-board.

Detects footprints whose reference designator starts with `J` (or whose
footprint name contains a connector keyword), figures out which side of
the footprint is the "body" (longer courtyard extent) and which is the
"mouth" (shorter courtyard extent), then rotates the placement so the
mouth faces the nearest board edge.

This runs as a post-pipeline step. It edits .kicad_pcb in place but only
changes the `(at x y rot)` line of matching footprints — pad nets, vias,
and routed traces are unaffected.

Usage:
    orient_edge_connectors.py <pcb_path> [--edge-distance N] [--verbose]

Heuristic:
- A footprint is "near an edge" if its courtyard touches or comes within
  --edge-distance mm of any Edge.Cuts line.
- Mating face = the shorter axis of asymmetric courtyard extent. For a
  symmetric courtyard (square-ish connector), we leave it alone.
- Final rotation snaps to the nearest 90° multiple.
"""
import argparse
import math
import re
import sys
from pathlib import Path

CONNECTOR_KEYWORDS = (
    "USB", "Connector", "TerminalBlock", "Terminal_Block", "RJ45",
    "HDMI", "DSub", "MicroSD", "BarrelJack", "Header", "Pin_Header",
    "JST", "Molex", "Phoenix", "Audio_Jack",
)

FOOTPRINT_OPENER = "(footprint"


def find_blocks(text: str, opener: str):
    """Yield (start, end) of top-level S-expr blocks beginning with `opener`."""
    i = 0
    L = len(opener)
    while True:
        i = text.find(opener, i)
        if i < 0:
            return
        depth = 0
        j = i
        while j < len(text):
            c = text[j]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    j += 1
                    break
            j += 1
        yield i, j
        i = j


def board_extents(text: str) -> tuple[float, float, float, float]:
    pts: list[tuple[float, float]] = []
    for s, e in find_blocks(text, "(gr_line"):
        sub = text[s:e]
        if 'Edge.Cuts' not in sub:
            continue
        sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', sub)
        em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', sub)
        if sm and em:
            pts.append((float(sm.group(1)), float(sm.group(2))))
            pts.append((float(em.group(1)), float(em.group(2))))
    # Also include arcs / poly outlines as endpoints
    for s, e in find_blocks(text, "(gr_arc"):
        sub = text[s:e]
        if 'Edge.Cuts' not in sub:
            continue
        for tok in ("start", "mid", "end"):
            m = re.search(rf'\({tok}\s+([-\d.]+)\s+([-\d.]+)\)', sub)
            if m:
                pts.append((float(m.group(1)), float(m.group(2))))
    if not pts:
        raise SystemExit("No Edge.Cuts geometry found.")
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def parse_footprint(block: str):
    """Extract reference, footprint name, position, rotation, and local courtyard bounds."""
    fp_match = re.match(r'\(footprint\s+"([^"]+)"', block)
    fp_name = fp_match.group(1) if fp_match else ""

    at_match = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', block)
    if not at_match:
        return None
    x = float(at_match.group(1))
    y = float(at_match.group(2))
    rot = float(at_match.group(3) or 0.0)
    at_span = at_match.span()

    ref_match = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', block)
    ref = ref_match.group(1) if ref_match else ""

    # CrtYd extents (footprint local coords). Walk fp_line, fp_rect, fp_poly.
    xs: list[float] = []
    ys: list[float] = []
    for opener in ("(fp_line", "(fp_rect"):
        for s, e in find_blocks(block, opener):
            sub = block[s:e]
            if 'F.CrtYd' not in sub and 'B.CrtYd' not in sub:
                continue
            sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', sub)
            em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', sub)
            if sm and em:
                xs.extend([float(sm.group(1)), float(em.group(1))])
                ys.extend([float(sm.group(2)), float(em.group(2))])
    for s, e in find_blocks(block, "(fp_poly"):
        sub = block[s:e]
        if 'F.CrtYd' not in sub and 'B.CrtYd' not in sub:
            continue
        for m in re.finditer(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)', sub):
            xs.append(float(m.group(1)))
            ys.append(float(m.group(2)))

    if not xs:
        return None  # No courtyard — skip

    return {
        "fp_name": fp_name,
        "ref": ref,
        "x": x,
        "y": y,
        "rot": rot,
        "at_span": at_span,
        "lx_min": min(xs),
        "lx_max": max(xs),
        "ly_min": min(ys),
        "ly_max": max(ys),
    }


def rotated_courtyard(fp, rot_deg: float):
    """Apply rotation to local courtyard extents, return new (lx_min, lx_max, ly_min, ly_max)."""
    rot_deg = rot_deg % 360
    if rot_deg == 0:
        return fp["lx_min"], fp["lx_max"], fp["ly_min"], fp["ly_max"]
    if rot_deg == 180:
        return -fp["lx_max"], -fp["lx_min"], -fp["ly_max"], -fp["ly_min"]
    if rot_deg == 90:
        # (x,y) -> (-y, x): old +X becomes +Y, old +Y becomes -X
        return -fp["ly_max"], -fp["ly_min"], fp["lx_min"], fp["lx_max"]
    if rot_deg == 270:
        # (x,y) -> (y, -x)
        return fp["ly_min"], fp["ly_max"], -fp["lx_max"], -fp["lx_min"]
    raise ValueError(f"Unsupported rotation {rot_deg}")


def is_connector(fp) -> bool:
    if fp["ref"].startswith("J"):
        return True
    fname = fp["fp_name"]
    return any(k in fname for k in CONNECTOR_KEYWORDS)


def pick_orientation(fp, board_x_min, board_x_max, board_y_min, board_y_max):
    """Return (best_rot, side) so the mouth faces the nearest edge.

    Mouth side is determined by which courtyard extent (in local coords) is
    SHORTER on each axis — that's the open mating face.
    """
    pos_x, pos_y = fp["x"], fp["y"]

    # Determine local mouth direction (which way is the SHORT side?)
    pos_x_extent = fp["lx_max"]   # how far +X
    neg_x_extent = -fp["lx_min"]  # how far -X
    pos_y_extent = fp["ly_max"]
    neg_y_extent = -fp["ly_min"]

    x_asym = abs(pos_x_extent - neg_x_extent)
    y_asym = abs(pos_y_extent - neg_y_extent)

    # Choose the more asymmetric axis. If neither is significantly asymmetric, skip.
    if max(x_asym, y_asym) < 0.5:
        return None, None

    if y_asym >= x_asym:
        # Mouth is on the side with SHORTER extent
        local_mouth_dir = (0, +1) if pos_y_extent < neg_y_extent else (0, -1)
    else:
        local_mouth_dir = (+1, 0) if pos_x_extent < neg_x_extent else (-1, 0)

    # Distances from footprint origin to each board edge
    dists = {
        "top":    pos_y - board_y_min,    # face "out" toward -Y
        "bottom": board_y_max - pos_y,    # face out toward +Y
        "left":   pos_x - board_x_min,    # face out toward -X
        "right":  board_x_max - pos_x,    # face out toward +X
    }
    nearest_side = min(dists, key=dists.get)
    out_dir_map = {
        "top":    (0, -1),
        "bottom": (0, +1),
        "left":   (-1, 0),
        "right":  (+1, 0),
    }
    target = out_dir_map[nearest_side]

    # Find rotation r such that rotate(local_mouth_dir, r) == target
    # rotate(vx, vy, r): r=0 -> (x,y); r=90 -> (-y, x); r=180 -> (-x,-y); r=270 -> (y, -x)
    def rot(v, r):
        x, y = v
        r = r % 360
        if r == 0: return (x, y)
        if r == 90: return (-y, x)
        if r == 180: return (-x, -y)
        if r == 270: return (y, -x)
        return v

    for r in (0, 90, 180, 270):
        if rot(local_mouth_dir, r) == target:
            return r, nearest_side
    return None, None


def snap_to_edge(fp, rot, side, bx_min, bx_max, by_min, by_max):
    """Move footprint so the mouth side of its rotated courtyard sits flush with the board edge."""
    cx_min, cx_max, cy_min, cy_max = rotated_courtyard(fp, rot)
    new_x, new_y = fp["x"], fp["y"]
    if side == "top":
        # mouth at -Y direction → cy_min should equal 0 in board coords
        new_y = by_min - cy_min
    elif side == "bottom":
        new_y = by_max - cy_max
    elif side == "left":
        new_x = bx_min - cx_min
    elif side == "right":
        new_x = bx_max - cx_max
    return new_x, new_y


def main():
    p = argparse.ArgumentParser()
    p.add_argument("pcb_path")
    p.add_argument("--edge-distance", type=float, default=8.0,
                   help="Footprint must be within N mm of an edge to be re-oriented")
    p.add_argument("--verbose", action="store_true")
    p.add_argument("--dry-run", action="store_true")
    args = p.parse_args()

    pcb_path = Path(args.pcb_path)
    text = pcb_path.read_text()

    bx_min, bx_max, by_min, by_max = board_extents(text)
    if args.verbose:
        print(f"board: {bx_min:.2f}..{bx_max:.2f} x {by_min:.2f}..{by_max:.2f}")

    edits: list[tuple[int, int, str, str]] = []  # (start, end, old_at, new_at)
    n_seen = 0
    n_changed = 0
    for fs, fe in find_blocks(text, FOOTPRINT_OPENER):
        block = text[fs:fe]
        fp = parse_footprint(block)
        if not fp or not is_connector(fp):
            continue
        n_seen += 1

        # Edge proximity check: courtyard distance to nearest edge
        # Use rotated courtyard so the check uses the actual current footprint.
        cx_min, cx_max, cy_min, cy_max = rotated_courtyard(fp, fp["rot"])
        abs_x_min = fp["x"] + cx_min
        abs_x_max = fp["x"] + cx_max
        abs_y_min = fp["y"] + cy_min
        abs_y_max = fp["y"] + cy_max
        edge_dist = min(
            abs_x_min - bx_min,
            bx_max - abs_x_max,
            abs_y_min - by_min,
            by_max - abs_y_max,
        )
        if edge_dist > args.edge_distance:
            if args.verbose:
                print(f"  {fp['ref']:5s} ({fp['fp_name']}): {edge_dist:.1f}mm from edge — skip")
            continue

        new_rot, side = pick_orientation(fp, bx_min, bx_max, by_min, by_max)
        if new_rot is None:
            if args.verbose:
                print(f"  {fp['ref']:5s}: courtyard symmetric — skip")
            continue

        # Snap mouth flush with the target board edge.
        new_x, new_y = snap_to_edge(fp, new_rot, side, bx_min, bx_max, by_min, by_max)

        if (
            int(new_rot) == int(fp["rot"]) % 360
            and abs(new_x - fp["x"]) < 0.05
            and abs(new_y - fp["y"]) < 0.05
        ):
            if args.verbose:
                print(f"  {fp['ref']:5s}: already oriented toward {side} (rot={int(new_rot)}°)")
            continue

        # Build the new (at ...) replacement
        old_at_str = text[fp["at_span"][0]:fp["at_span"][1]]
        new_at_str = f"(at {new_x:.4f} {new_y:.4f} {new_rot:.0f})"
        edits.append((fs + fp["at_span"][0], fs + fp["at_span"][1], old_at_str, new_at_str))
        print(
            f"  {fp['ref']:5s} ({fp['fp_name']}): edge={side}, "
            f"rot {int(fp['rot'])}°->{int(new_rot)}°, "
            f"pos ({fp['x']:.2f},{fp['y']:.2f})->({new_x:.2f},{new_y:.2f})"
        )
        n_changed += 1

    if not edits:
        print(f"orient_edge_connectors: {n_seen} connector(s) seen, none re-oriented")
        return

    # Apply edits in reverse so positions stay valid
    edits.sort(key=lambda e: e[0], reverse=True)
    out = text
    for start, end, _, new_at in edits:
        out = out[:start] + new_at + out[end:]

    if args.dry_run:
        print(f"orient_edge_connectors: would re-orient {n_changed}/{n_seen} connector(s) (dry-run)")
        return

    pcb_path.write_text(out)
    print(f"orient_edge_connectors: re-oriented {n_changed}/{n_seen} connector(s) in {pcb_path}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Extract per-component placement (refdes → x, y, rot, w, h) from a .kicad_pcb.

Used by the companion site to draw a BOM↔board overlay: hovering a BOM row
highlights the matching component bounding box on the PCB top SVG.

Usage:
    python extract_placement.py <pcb_path>

Outputs JSON to stdout:
    {
      "board": {"width": <mm>, "height": <mm>, "x_min": <mm>, "y_min": <mm>},
      "components": {
        "J1": {"x": 29.10, "y": 27.52, "rot": 0, "w": 1.7, "h": 55.04, "value": "ESP32-Header1", "footprint": "PinHeader_1x22_..."},
        ...
      }
    }

Dimensions are in mm, in the same coordinate space as the SVG renders'
viewBox (which uses the .kicad_pcb's native coords).
"""
import json
import math
import sys
from pathlib import Path


def parse(pcb_path: str) -> dict:
    """Extract per-component placement (board-coord center + bbox) and the
    overall board edge from a .kicad_pcb file.

    Tree-walks the parsed sexpr — eliminates the regex pile that picked
    up a property's nested (at …) as the footprint anchor and the
    `\\(gr_line\\s+(.+?)\\)\\s*$` MULTILINE regex that only matched
    single-line gr_lines.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed
    from add_cartouche import board_extents

    text = Path(pcb_path).read_text()
    try:
        tree = parse_sexpr_typed(text)
    except ValueError:
        return {"board": {"width": 0, "height": 0, "x_min": 0, "y_min": 0,
                           "x_max": 0, "y_max": 0}, "components": {}}
    if not isinstance(tree, list):
        return {"board": {"width": 0, "height": 0, "x_min": 0, "y_min": 0,
                           "x_max": 0, "y_max": 0}, "components": {}}

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    components: dict = {}
    for fp_node in tree[1:]:
        if not (isinstance(fp_node, list) and fp_node
                and isinstance(fp_node[0], Symbol) and fp_node[0].name == "footprint"):
            continue
        footprint = fp_node[1] if len(fp_node) >= 2 and isinstance(fp_node[1], str) else ""

        fx = fy = rot = 0.0
        has_at = False
        ref = ""
        value = ""
        pads: list[tuple[float, float, float, float]] = []
        crty_xs: list[float] = []
        crty_ys: list[float] = []

        for child in fp_node[2:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name == "at" and len(child) >= 3:
                pt = _xy(child[1], child[2])
                if pt:
                    fx, fy = pt
                    has_at = True
                if len(child) >= 4:
                    r = _flt(child[3])
                    if r is not None:
                        rot = r
            elif tag.name == "property" and len(child) >= 3:
                if isinstance(child[1], str) and isinstance(child[2], str):
                    if child[1] == "Reference":
                        ref = child[2]
                    elif child[1] == "Value":
                        value = child[2]
            elif tag.name == "pad":
                if len(child) < 4:
                    continue
                pad_at = pad_size = None
                for c in child[4:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "at" and len(c) >= 3 and pad_at is None:
                        pad_at = _xy(c[1], c[2])
                    elif ct.name == "size" and len(c) >= 3 and pad_size is None:
                        pad_size = _xy(c[1], c[2])
                if pad_at and pad_size:
                    pads.append((pad_at[0], pad_at[1], pad_size[0], pad_size[1]))
            elif tag.name in ("fp_line", "fp_rect", "fp_arc", "fp_circle"):
                layer = ""
                start_pt = end_pt = mid_pt = center_pt = None
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "layer" and len(c) >= 2 and isinstance(c[1], str):
                        layer = c[1]
                    elif ct.name == "start" and len(c) >= 3:
                        start_pt = _xy(c[1], c[2])
                    elif ct.name == "end" and len(c) >= 3:
                        end_pt = _xy(c[1], c[2])
                    elif ct.name == "mid" and len(c) >= 3:
                        mid_pt = _xy(c[1], c[2])
                    elif ct.name == "center" and len(c) >= 3:
                        center_pt = _xy(c[1], c[2])
                if layer not in ("F.CrtYd", "B.CrtYd"):
                    continue
                if tag.name in ("fp_line", "fp_rect") and start_pt and end_pt:
                    crty_xs.extend([start_pt[0], end_pt[0]])
                    crty_ys.extend([start_pt[1], end_pt[1]])
                elif tag.name == "fp_arc":
                    for pt in (start_pt, mid_pt, end_pt):
                        if pt:
                            crty_xs.append(pt[0])
                            crty_ys.append(pt[1])
                elif tag.name == "fp_circle" and center_pt and end_pt:
                    cx, cy = center_pt
                    ex, ey = end_pt
                    radius = math.hypot(ex - cx, ey - cy)
                    crty_xs.extend([cx - radius, cx + radius])
                    crty_ys.extend([cy - radius, cy + radius])

        if not has_at or not ref:
            continue

        if pads:
            xs_min = min(px - pw / 2 for px, _, pw, _ in pads)
            xs_max = max(px + pw / 2 for px, _, pw, _ in pads)
            ys_min = min(py - ph / 2 for _, py, _, ph in pads)
            ys_max = max(py + ph / 2 for _, py, _, ph in pads)
        else:
            xs_min = xs_max = ys_min = ys_max = None

        if crty_xs:
            xs_min = min(crty_xs) if xs_min is None else min(xs_min, min(crty_xs))
            xs_max = max(crty_xs) if xs_max is None else max(xs_max, max(crty_xs))
            ys_min = min(crty_ys) if ys_min is None else min(ys_min, min(crty_ys))
            ys_max = max(crty_ys) if ys_max is None else max(ys_max, max(crty_ys))

        if xs_min is None:
            continue

        local_w = xs_max - xs_min
        local_h = ys_max - ys_min
        local_cx = (xs_max + xs_min) / 2
        local_cy = (ys_max + ys_min) / 2

        a = math.radians(rot)
        ca, sa = math.cos(a), math.sin(a)
        offset_x = local_cx * ca - local_cy * sa
        offset_y = local_cx * sa + local_cy * ca
        center_x = fx + offset_x
        center_y = fy + offset_y

        if abs((rot % 180) - 90) < 1:
            bbox_w, bbox_h = local_h, local_w
        else:
            bbox_w, bbox_h = local_w, local_h

        components[ref] = {
            "x": round(center_x, 3),
            "y": round(center_y, 3),
            "rot": rot,
            "w": round(bbox_w, 3),
            "h": round(bbox_h, 3),
            "value": value,
            "footprint": footprint,
        }

    # Board edges via add_cartouche.board_extents (sexpr, cycle 11 — handles
    # gr_line, gr_rect, gr_arc on Edge.Cuts regardless of single/multi-line
    # formatting).
    try:
        x_min, x_max, y_min, y_max = board_extents(text)
        # board_extents returns (0, 100, 0, 100) when no Edge.Cuts shapes
        # exist; fall through to component-bbox fallback in that case.
        if (x_min, x_max, y_min, y_max) == (0.0, 100.0, 0.0, 100.0):
            raise ValueError
    except (ValueError, SystemExit):
        # Fall back to component bbox
        x_min = min(c["x"] - c["w"] / 2 for c in components.values()) if components else 0
        x_max = max(c["x"] + c["w"] / 2 for c in components.values()) if components else 100
        y_min = min(c["y"] - c["h"] / 2 for c in components.values()) if components else 0
        y_max = max(c["y"] + c["h"] / 2 for c in components.values()) if components else 100

    return {
        "board": {
            "width": round(x_max - x_min, 3),
            "height": round(y_max - y_min, 3),
            "x_min": round(x_min, 3),
            "y_min": round(y_min, 3),
            "x_max": round(x_max, 3),
            "y_max": round(y_max, 3),
        },
        "components": components,
    }


def main():
    if len(sys.argv) < 2:
        print("Usage: extract_placement.py <pcb_path>", file=sys.stderr)
        sys.exit(1)
    out = parse(sys.argv[1])
    json.dump(out, sys.stdout, indent=2)
    print()


if __name__ == "__main__":
    main()

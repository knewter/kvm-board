#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Extract footprint bounding boxes from a finalized .kicad_pcb file.

Usage:
    python extract_extents.py <pcb_path>

Outputs JSON to stdout: {ref: {width, height, origin_offset_x, origin_offset_y}, ...}

The bounding box is computed from all pad positions (relative to the footprint
origin). origin_offset is how far the footprint origin (0,0 in local coords)
is from the bounding box center — used to position components so their visual
center aligns rather than their pin-1 origin.
"""
import json
import math
import sys
from pathlib import Path


def extract_extents(pcb_path: str) -> dict:
    """Extract per-footprint local-coord bounding box + pad positions.

    Walks the parsed sexpr tree of the .kicad_pcb file. For each
    footprint:
      - reads pad (at …) and (size …) from the (pad …) child structurally,
      - reads courtyard fp_line / fp_arc / fp_rect / fp_circle on
        F.CrtYd or B.CrtYd by checking the (layer …) child directly,
      - combines pad extents + courtyard extents into a final bbox.

    Pad names can be quoted strings ("1"), empty (""), or bare symbols
    (1) — the parser exposes both forms uniformly.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    content = Path(pcb_path).read_text()
    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return {}
    if not isinstance(tree, list):
        return {}

    result: dict = {}

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    for fp_node in tree[1:]:
        if not (isinstance(fp_node, list) and fp_node
                and isinstance(fp_node[0], Symbol) and fp_node[0].name == "footprint"):
            continue

        ref = ""
        pad_extents: list[tuple[float, float, float, float]] = []
        pad_locals: dict = {}
        crty_xs: list[float] = []
        crty_ys: list[float] = []

        for child in fp_node[2:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue

            if tag.name == "property" and len(child) >= 3:
                if (isinstance(child[1], str) and child[1] == "Reference"
                        and isinstance(child[2], str)):
                    ref = child[2]

            elif tag.name == "pad":
                # (pad <name> <type> <shape> (at X Y [rot]) (size W H) …)
                if len(child) < 4:
                    continue
                pad_name = child[1] if isinstance(child[1], str) else (
                    child[1].name if isinstance(child[1], Symbol) else ""
                )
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
                if pad_at is None:
                    continue
                lx, ly = pad_at
                if pad_name not in pad_locals:
                    pad_locals[pad_name] = [round(lx, 4), round(ly, 4)]
                pw, ph = pad_size if pad_size else (0.3, 0.3)
                half_w, half_h = pw / 2.0, ph / 2.0
                pad_extents.append(
                    (lx - half_w, lx + half_w, ly - half_h, ly + half_h)
                )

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
                    r = math.hypot(ex - cx, ey - cy)
                    crty_xs.extend([cx - r, cx + r])
                    crty_ys.extend([cy - r, cy + r])

        if not ref:
            continue
        if not pad_extents and not crty_xs:
            continue

        if pad_extents:
            min_x = min(e[0] for e in pad_extents)
            max_x = max(e[1] for e in pad_extents)
            min_y = min(e[2] for e in pad_extents)
            max_y = max(e[3] for e in pad_extents)
        else:
            min_x = max_x = min_y = max_y = None

        if crty_xs:
            min_x = min(crty_xs) if min_x is None else min(min_x, min(crty_xs))
            max_x = max(crty_xs) if max_x is None else max(max_x, max(crty_xs))
            min_y = min(crty_ys) if min_y is None else min(min_y, min(crty_ys))
            max_y = max(crty_ys) if max_y is None else max(max_y, max(crty_ys))

        if min_x is None:
            continue

        width = max_x - min_x
        height = max_y - min_y
        center_x = (min_x + max_x) / 2.0
        center_y = (min_y + max_y) / 2.0

        result[ref] = {
            "width": round(width, 2),
            "height": round(height, 2),
            "origin_offset_x": round(center_x, 2),
            "origin_offset_y": round(center_y, 2),
            "pads": pad_locals,
        }

    return result


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: extract_extents.py <pcb_path>", file=sys.stderr)
        sys.exit(1)

    extents = extract_extents(sys.argv[1])
    json.dump(extents, sys.stdout, indent=2)

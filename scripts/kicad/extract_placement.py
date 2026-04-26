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
import re
import sys
from pathlib import Path


def parse(pcb_path: str) -> dict:
    text = Path(pcb_path).read_text()

    # Each footprint block runs from "(footprint" to the next one (or end of file).
    fp_starts = [m.start() for m in re.finditer(r'\(footprint\s+"', text)]

    components: dict = {}

    for idx, start in enumerate(fp_starts):
        end = fp_starts[idx + 1] if idx + 1 < len(fp_starts) else len(text)
        block = text[start:end]

        # Footprint name (after `(footprint "...")`)
        fp_match = re.match(r'\(footprint\s+"([^"]+)"', block)
        footprint = fp_match.group(1) if fp_match else ""

        # The first (at X Y [ROT]) inside this block is the footprint placement.
        at_match = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', block[: 1500])
        if not at_match:
            continue
        fx = float(at_match.group(1))
        fy = float(at_match.group(2))
        rot = float(at_match.group(3) or 0)

        # Reference: (property "Reference" "J1" ...)
        ref_match = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', block)
        if not ref_match:
            continue
        ref = ref_match.group(1)

        # Value
        val_match = re.search(r'\(property\s+"Value"\s+"([^"]+)"', block)
        value = val_match.group(1) if val_match else ""

        # Per-pad offsets (relative to footprint origin) to compute bbox.
        # (pad "N" through_hole circle (at X Y [rot]) (size W H) ...)
        # or (pad "N" smd rect (at X Y) (size W H) ...)
        pads: list[tuple[float, float, float, float]] = []
        for pad_match in re.finditer(
            r'\(pad\s+"[^"]*"\s+\S+\s+\S+\s*\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)\s*\(size\s+([-\d.]+)\s+([-\d.]+)\)',
            block,
        ):
            px = float(pad_match.group(1))
            py = float(pad_match.group(2))
            pw = float(pad_match.group(4))
            ph = float(pad_match.group(5))
            pads.append((px, py, pw, ph))

        if not pads:
            # No pads found: degenerate, skip.
            continue

        # Bounding box in footprint-local coords (pad centers ± half size).
        xs_min = min(px - pw / 2 for px, _, pw, _ in pads)
        xs_max = max(px + pw / 2 for px, _, pw, _ in pads)
        ys_min = min(py - ph / 2 for _, py, _, ph in pads)
        ys_max = max(py + ph / 2 for _, py, _, ph in pads)

        # Local bbox dimensions (before rotation). For overlays we use absolute
        # board-coord center + half-extents; rotation just spins the rectangle.
        local_w = xs_max - xs_min
        local_h = ys_max - ys_min
        local_cx = (xs_max + xs_min) / 2
        local_cy = (ys_max + ys_min) / 2

        # Rotate the local center offset by `rot` degrees about the footprint origin
        # to get the board-frame offset of the bbox center.
        import math
        a = math.radians(rot)
        ca, sa = math.cos(a), math.sin(a)
        offset_x = local_cx * ca - local_cy * sa
        offset_y = local_cx * sa + local_cy * ca

        center_x = fx + offset_x
        center_y = fy + offset_y

        # If footprint is rotated 90°/270°, the bbox swaps axes for our axis-aligned overlay.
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

    # Board edges: parse (gr_line ...) and (gr_arc ...) on Edge.Cuts, take min/max.
    # The earlier `[^)]*?` regex was wrong — gr_line bodies contain `(stroke ...)`
    # blocks with `)` characters, so a no-paren gap can't match across them.
    # Instead, find each top-level gr_line block and check its body for Edge.Cuts.
    edge_pts: list[tuple[float, float]] = []
    for m in re.finditer(r'\(gr_line\s+(.+?)\)\s*$', text, re.MULTILINE):
        body = m.group(1)
        if '"Edge.Cuts"' not in body:
            continue
        sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', body)
        em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', body)
        if sm and em:
            edge_pts.append((float(sm.group(1)), float(sm.group(2))))
            edge_pts.append((float(em.group(1)), float(em.group(2))))
    for m in re.finditer(r'\(gr_arc\s+(.+?)\)\s*$', text, re.MULTILINE):
        body = m.group(1)
        if '"Edge.Cuts"' not in body:
            continue
        for kw in ("start", "mid", "end"):
            am = re.search(r'\(' + kw + r'\s+([-\d.]+)\s+([-\d.]+)\)', body)
            if am:
                edge_pts.append((float(am.group(1)), float(am.group(2))))

    if edge_pts:
        x_min = min(x for x, _ in edge_pts)
        x_max = max(x for x, _ in edge_pts)
        y_min = min(y for _, y in edge_pts)
        y_max = max(y for _, y in edge_pts)
    else:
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

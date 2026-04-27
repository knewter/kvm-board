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

        def _scan_balanced_local(opener: str) -> list[str]:
            blocks_out: list[str] = []
            i = 0
            tag = "(" + opener
            while True:
                i = block.find(tag, i)
                if i < 0:
                    return blocks_out
                depth = 0
                j = i
                while j < len(block):
                    if block[j] == "(":
                        depth += 1
                    elif block[j] == ")":
                        depth -= 1
                        if depth == 0:
                            j += 1
                            break
                    j += 1
                blocks_out.append(block[i:j])
                i = j

        # Per-pad offsets (relative to footprint origin) to compute bbox.
        # Pad names may be quoted, empty quoted strings for NPTHs, or
        # unquoted atoms in older/generated footprints.
        pads: list[tuple[float, float, float, float]] = []
        for pad_match in re.finditer(
            r'\(pad\s+(?:"[^"]*"|[^\s()]+)\s+\S+\s+\S+\s*\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)\s*\(size\s+([-\d.]+)\s+([-\d.]+)\)',
            block,
        ):
            px = float(pad_match.group(1))
            py = float(pad_match.group(2))
            pw = float(pad_match.group(4))
            ph = float(pad_match.group(5))
            pads.append((px, py, pw, ph))

        if pads:
            # Bounding box in footprint-local coords (pad centers ± half size).
            xs_min = min(px - pw / 2 for px, _, pw, _ in pads)
            xs_max = max(px + pw / 2 for px, _, pw, _ in pads)
            ys_min = min(py - ph / 2 for _, py, _, ph in pads)
            ys_max = max(py + ph / 2 for _, py, _, ph in pads)
        else:
            xs_min = xs_max = ys_min = ys_max = None

        # Expand by F.CrtYd / B.CrtYd outline if present (real keep-out zone).
        crty_xs: list[float] = []
        crty_ys: list[float] = []
        for fp_block in _scan_balanced_local("fp_line"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            sm2 = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            em2 = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            if sm2 and em2:
                crty_xs.extend([float(sm2.group(1)), float(em2.group(1))])
                crty_ys.extend([float(sm2.group(2)), float(em2.group(2))])
        for fp_block in _scan_balanced_local("fp_arc"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            for kw in ("start", "mid", "end"):
                am2 = re.search(r'\(' + kw + r'\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
                if am2:
                    crty_xs.append(float(am2.group(1)))
                    crty_ys.append(float(am2.group(2)))
        for fp_block in _scan_balanced_local("fp_circle"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            cm2 = re.search(
                r'\(center\s+([-\d.]+)\s+([-\d.]+)\).*?\(end\s+([-\d.]+)\s+([-\d.]+)\)',
                fp_block,
                re.DOTALL,
            )
            if cm2:
                cx = float(cm2.group(1))
                cy = float(cm2.group(2))
                ex = float(cm2.group(3))
                ey = float(cm2.group(4))
                radius = math.hypot(ex - cx, ey - cy)
                crty_xs.extend([cx - radius, cx + radius])
                crty_ys.extend([cy - radius, cy + radius])
        if crty_xs:
            xs_min = min(crty_xs) if xs_min is None else min(xs_min, min(crty_xs))
            xs_max = max(crty_xs) if xs_max is None else max(xs_max, max(crty_xs))
            ys_min = min(crty_ys) if ys_min is None else min(ys_min, min(crty_ys))
            ys_max = max(crty_ys) if ys_max is None else max(ys_max, max(crty_ys))

        if xs_min is None or xs_max is None or ys_min is None or ys_max is None:
            # No geometry found: degenerate placeholder, skip.
            continue

        # Local bbox dimensions (before rotation). For overlays we use absolute
        # board-coord center + half-extents; rotation just spins the rectangle.
        local_w = xs_max - xs_min
        local_h = ys_max - ys_min
        local_cx = (xs_max + xs_min) / 2
        local_cy = (ys_max + ys_min) / 2

        # Rotate the local center offset by `rot` degrees about the footprint origin
        # to get the board-frame offset of the bbox center.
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

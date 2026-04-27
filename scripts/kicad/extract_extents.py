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
import re
import sys
from pathlib import Path


def extract_extents(pcb_path: str) -> dict:
    content = Path(pcb_path).read_text()

    # Find all footprint block starts.
    fp_starts = [m.start() for m in re.finditer(r'\(footprint\s+"[^"]*"', content)]

    result = {}

    for idx, start in enumerate(fp_starts):
        end = fp_starts[idx + 1] if idx + 1 < len(fp_starts) else len(content)
        block = content[start:end]

        # Get footprint rotation (needed to orient pad sizes correctly)
        fp_rot = 0.0

        # New format: position in Reference property
        ref_prop = re.search(
            r'\(property\s+"Reference"\s+"([^"]+)"[^\n]*\n\s+\(at\s+([\d.-]+)\s+([\d.-]+)(?:\s+([\d.-]+))?\)',
            block[:3000]
        )
        if ref_prop:
            ref = ref_prop.group(1)
            fp_rot = float(ref_prop.group(4) or 0)
        else:
            # Old format: (at ...) right after footprint line
            old_at = re.search(
                r'^\(footprint[^\n]*\n\s+\(at\s+([\d.]+)\s+([\d.]+)(?:\s+([\d.]+))?\)',
                block
            )
            ref_m = re.search(r'"Reference"\s+"([^"]+)"', block[:2000])
            if old_at and ref_m:
                ref = ref_m.group(1)
                fp_rot = float(old_at.group(3) or 0)
            else:
                continue

        def _scan_balanced(opener: str) -> list[str]:
            """Yield every balanced (opener ...) block starting in `block`."""
            blocks: list[str] = []
            i = 0
            tag = "(" + opener
            while True:
                i = block.find(tag, i)
                if i < 0:
                    return blocks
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
                blocks.append(block[i:j])
                i = j

        # Collect all pad local positions and sizes. KiCad may write pad names
        # as quoted strings, empty strings for NPTHs, or unquoted atoms in
        # older/generated footprints.
        pad_extents = []  # list of (min_x, max_x, min_y, max_y) per pad
        pad_locals = {}   # pad_name -> [local_x, local_y]
        pad_pattern = re.compile(r'\(pad\s+(?:"([^"]*)"|([^\s()]+))\s+\w+\s+\w+')
        for pm in pad_pattern.finditer(block):
            pad_name = pm.group(1) if pm.group(1) is not None else pm.group(2)
            after = block[pm.start():pm.start() + 500]
            at_m = re.search(r'\(at\s+([\d.-]+)\s+([\d.-]+)', after)
            size_m = re.search(r'\(size\s+([\d.]+)\s+([\d.]+)\)', after)
            if not at_m:
                continue

            lx, ly = float(at_m.group(1)), float(at_m.group(2))
            # Record per-pad local position. KiCad pad (at x y) is
            # relative to the footprint origin, BEFORE footprint rotation.
            # Multiple pads may share a pad_name (multi-shape thermal pads
            # or duplicate pin-1 markers); first occurrence wins.
            if pad_name not in pad_locals:
                pad_locals[pad_name] = [round(lx, 4), round(ly, 4)]

            # Pad size (local, before footprint rotation)
            if size_m:
                pw, ph = float(size_m.group(1)), float(size_m.group(2))
            else:
                pw, ph = 0.3, 0.3  # fallback for pads without explicit size

            half_w, half_h = pw / 2.0, ph / 2.0

            # Pad extent in local footprint coordinates
            pad_extents.append((
                lx - half_w, lx + half_w,
                ly - half_h, ly + half_h,
            ))

        if not pad_extents:
            min_x = max_x = min_y = max_y = None
        else:
            # Overall bounding box in local footprint coordinates
            min_x = min(e[0] for e in pad_extents)
            max_x = max(e[1] for e in pad_extents)
            min_y = min(e[2] for e in pad_extents)
            max_y = max(e[3] for e in pad_extents)

        # Expand bbox by F.CrtYd / B.CrtYd footprint outline if present.
        # Courtyards represent the keep-out zone the placer should respect;
        # using them instead of pad-only bbox prevents body-vs-body collisions
        # (e.g. screw terminal plastic body bumping into pin header plastic body)
        # that pad bboxes silently allow.
        crty_xs: list[float] = []
        crty_ys: list[float] = []

        for fp_block in _scan_balanced("fp_line"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            if sm and em:
                crty_xs.extend([float(sm.group(1)), float(em.group(1))])
                crty_ys.extend([float(sm.group(2)), float(em.group(2))])
        for fp_block in _scan_balanced("fp_arc"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            for kw in ("start", "mid", "end"):
                am = re.search(r'\(' + kw + r'\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
                if am:
                    crty_xs.append(float(am.group(1)))
                    crty_ys.append(float(am.group(2)))
        for fp_block in _scan_balanced("fp_rect"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', fp_block)
            if sm and em:
                crty_xs.extend([float(sm.group(1)), float(em.group(1))])
                crty_ys.extend([float(sm.group(2)), float(em.group(2))])
        for fp_block in _scan_balanced("fp_circle"):
            if '"F.CrtYd"' not in fp_block and '"B.CrtYd"' not in fp_block:
                continue
            cm = re.search(
                r'\(center\s+([-\d.]+)\s+([-\d.]+)\).*?\(end\s+([-\d.]+)\s+([-\d.]+)\)',
                fp_block,
                re.DOTALL,
            )
            if cm:
                cx = float(cm.group(1))
                cy = float(cm.group(2))
                ex = float(cm.group(3))
                ey = float(cm.group(4))
                r = math.hypot(ex - cx, ey - cy)
                crty_xs.extend([cx - r, cx + r])
                crty_ys.extend([cy - r, cy + r])

        if crty_xs:
            min_x = min(crty_xs) if min_x is None else min(min_x, min(crty_xs))
            max_x = max(crty_xs) if max_x is None else max(max_x, max(crty_xs))
            min_y = min(crty_ys) if min_y is None else min(min_y, min(crty_ys))
            max_y = max(crty_ys) if max_y is None else max(max_y, max(crty_ys))

        if min_x is None or max_x is None or min_y is None or max_y is None:
            continue

        # If footprint is rotated 90/270, the placed bounding box swaps w/h
        # But we report in LOCAL coords (before rotation) so the placer can
        # apply rotation itself.
        width = max_x - min_x
        height = max_y - min_y

        # Origin offset: footprint origin (0,0 local) vs bbox center
        center_x = (min_x + max_x) / 2.0
        center_y = (min_y + max_y) / 2.0

        result[ref] = {
            "width": round(width, 2),
            "height": round(height, 2),
            "origin_offset_x": round(center_x, 2),
            "origin_offset_y": round(center_y, 2),
            # Per-pad local positions (relative to footprint origin,
            # before footprint rotation). Used by the placer to compute
            # rotation-aware HPWL and to rotate the pin cluster around
            # the component center when a rotation hint is applied.
            "pads": pad_locals,
        }

    return result


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: extract_extents.py <pcb_path>", file=sys.stderr)
        sys.exit(1)

    extents = extract_extents(sys.argv[1])
    json.dump(extents, sys.stdout, indent=2)

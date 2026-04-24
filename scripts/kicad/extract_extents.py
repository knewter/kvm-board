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

        # Collect all pad local positions and sizes
        pad_extents = []  # list of (min_x, max_x, min_y, max_y) per pad
        pad_locals = {}   # pad_name -> [local_x, local_y]
        pad_pattern = re.compile(r'\(pad\s+"([^"]+)"\s+\w+\s+\w+')
        for pm in pad_pattern.finditer(block):
            pad_name = pm.group(1)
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
            continue

        # Overall bounding box in local footprint coordinates
        min_x = min(e[0] for e in pad_extents)
        max_x = max(e[1] for e in pad_extents)
        min_y = min(e[2] for e in pad_extents)
        max_y = max(e[3] for e in pad_extents)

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

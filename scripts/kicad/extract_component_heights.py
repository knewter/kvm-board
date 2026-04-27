#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Extract real per-component heights from KiCad 3D STEP models.

For each footprint in a .kicad_pcb file, look up the referenced STEP file,
parse its CARTESIAN_POINT entries, and record the max-z (height above the
PCB top surface) plus the x/y extent. Output a sidecar JSON mapping
refdes → { height_mm, width_mm, depth_mm, model }.

KiCad STEP models put z=0 at the component's seating plane; positive z is
above the PCB, negative z is the pin tail through the board. We want the
silhouette height above the board, so we take max(z), not max-min.
"""
import argparse
import json
import os
import re
import sys
from pathlib import Path

POINT_RE = re.compile(
    r'CARTESIAN_POINT\([^,]*,\s*\(\s*([\-0-9.E]+)\s*,\s*([\-0-9.E]+)\s*,\s*([\-0-9.E]+)\s*\)\s*\)'
)
FOOTPRINT_RE = re.compile(r'\(footprint\s+"([^"]+)"')
REF_RE = re.compile(r'\(property\s+"Reference"\s+"([^"]+)"')
MODEL_RE = re.compile(r'\(model\s+"([^"]+)"')

# KiCad path env vars → real dirs. The pipeline already runs in an
# environment where KICAD9_3DMODEL_DIR points at the system 3D model tree.
ENV_FALLBACKS = {
    "KICAD9_3DMODEL_DIR": "/usr/share/kicad/3dmodels",
    "KICAD8_3DMODEL_DIR": "/usr/share/kicad/3dmodels",
    "KICAD7_3DMODEL_DIR": "/usr/share/kicad/3dmodels",
    "KIPRJMOD": ".",
}


def resolve_model_path(raw: str, project_dir: Path) -> Path | None:
    """Resolve a `(model "...")` path with KiCad env vars to a real file."""
    p = raw
    # Substitute ${VAR} with environment or fallback.
    for var, fallback in ENV_FALLBACKS.items():
        val = os.environ.get(var, fallback)
        if var == "KIPRJMOD":
            val = str(project_dir)
        p = p.replace(f"${{{var}}}", val)
    path = Path(p)
    if not path.is_absolute():
        path = project_dir / path
    if path.exists():
        return path
    # KiCad sometimes ships .step but the file is actually under a different
    # sister dir. Try a couple of common alternatives.
    if not path.exists() and path.suffix.lower() == ".step":
        wrl = path.with_suffix(".wrl")
        if wrl.exists():
            return wrl
    return path if path.exists() else None


def parse_step_bbox(step_path: Path) -> tuple[float, float, float, float] | None:
    """Return (width_mm, depth_mm, height_mm, height_below_mm) for a STEP file.
    width = x extent, depth = y extent, height = max(z), height_below = -min(z)."""
    try:
        text = step_path.read_text(errors="ignore")
    except OSError:
        return None
    pts = POINT_RE.findall(text)
    if not pts:
        return None
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]
    return (
        max(xs) - min(xs),
        max(ys) - min(ys),
        max(zs),
        max(0.0, -min(zs)),
    )


def parse_footprints(pcb_path: Path) -> list[tuple[str, str]]:
    """Walk the .kicad_pcb and yield (refdes, model_path) pairs."""
    text = pcb_path.read_text(errors="ignore")
    out: list[tuple[str, str]] = []
    # The PCB groups footprints as top-level (footprint "...") blocks. Track
    # paren depth so we close out each footprint at its matching paren.
    i = 0
    n = len(text)
    while i < n:
        m = FOOTPRINT_RE.search(text, i)
        if not m:
            break
        # Scan from the footprint's opening paren until balanced.
        start = text.rfind("(", 0, m.end())
        depth = 0
        j = start
        while j < n:
            c = text[j]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    break
            j += 1
        block = text[start : j + 1]
        ref_m = REF_RE.search(block)
        model_m = MODEL_RE.search(block)
        if ref_m and model_m:
            out.append((ref_m.group(1), model_m.group(1)))
        i = j + 1
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("pcb_path")
    ap.add_argument("output_json")
    args = ap.parse_args()

    pcb_path = Path(args.pcb_path)
    project_dir = pcb_path.parent
    if not pcb_path.exists():
        print(f"error: {pcb_path} not found", file=sys.stderr)
        return 1

    cache: dict[str, tuple[float, float, float, float] | None] = {}
    refdes_data: dict[str, dict] = {}

    for ref, raw_model in parse_footprints(pcb_path):
        if raw_model in cache:
            bbox = cache[raw_model]
        else:
            resolved = resolve_model_path(raw_model, project_dir)
            bbox = parse_step_bbox(resolved) if resolved else None
            cache[raw_model] = bbox
        if bbox is None:
            continue
        w, d, h, hb = bbox
        refdes_data[ref] = {
            "width_mm": round(w, 3),
            "depth_mm": round(d, 3),
            "height_mm": round(h, 3),
            "below_pcb_mm": round(hb, 3),
            "model": Path(raw_model).name,
        }

    Path(args.output_json).write_text(json.dumps(refdes_data, indent=2))
    n_resolved = sum(1 for v in cache.values() if v is not None)
    n_total = len(cache)
    print(
        f"  component heights: {len(refdes_data)} refs from {n_resolved}/{n_total} "
        f"unique STEP models → {args.output_json}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

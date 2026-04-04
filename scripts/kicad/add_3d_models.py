#!/usr/bin/env python3
"""Add 3D models to PCB footprints from KiCad's footprint library.

Scans the PCB file for footprints, looks up each in the KiCad footprint
library, extracts the (model ...) block, and injects it into the PCB.

Usage:
    python add_3d_models.py hardware/kvm-carrier-routed.kicad_pcb
"""
import os
import re
import sys
from pathlib import Path

# KiCad footprint library paths (search order)
FOOTPRINT_DIRS = [
    "/usr/share/kicad/footprints",
    os.path.expanduser("~/.local/share/kicad/footprints"),
]

# Local 3D model fallback directory (for models not in system KiCad install)
LOCAL_3D_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "hardware", "3dmodels")


def find_footprint_library_path(fp_name: str) -> str | None:
    """Find the .kicad_mod file for a footprint name like 'Resistor_SMD:R_0402_1005Metric'."""
    if ":" not in fp_name:
        return None
    lib, name = fp_name.split(":", 1)
    for fp_dir in FOOTPRINT_DIRS:
        path = os.path.join(fp_dir, f"{lib}.pretty", f"{name}.kicad_mod")
        if os.path.exists(path):
            return path
    return None


def extract_model_block(kicad_mod_path: str) -> str | None:
    """Extract the (model ...) block from a .kicad_mod file."""
    with open(kicad_mod_path) as f:
        content = f.read()

    # Find (model ...) — may span multiple lines, match balanced parens
    idx = content.find("(model ")
    if idx < 0:
        return None

    depth = 0
    end = idx
    for i in range(idx, len(content)):
        if content[i] == "(":
            depth += 1
        elif content[i] == ")":
            depth -= 1
        if depth == 0:
            end = i + 1
            break

    block = content[idx:end]
    # Normalize KICAD version variable (KICAD8, KICAD9, KICAD10, etc.)
    block = re.sub(r'\$\{KICAD\d+_3DMODEL_DIR\}', '${KICAD_3DMODEL_DIR}', block)
    return "\t\t" + block


def add_models_to_pcb(pcb_path: str) -> int:
    """Add 3D model references to all footprints in a PCB file."""
    with open(pcb_path) as f:
        content = f.read()

    # Find all footprint blocks and their names
    # Pattern: (footprint "Lib:Name" at the start of a footprint block
    fp_pattern = re.compile(r'(\(footprint "([^"]+)")')
    matches = list(fp_pattern.finditer(content))

    added = 0
    skipped = 0
    not_found = set()

    # Process in reverse order so string indices remain valid
    for match in reversed(matches):
        fp_name = match.group(2)
        fp_start = match.start()

        # Check if this footprint already has a model
        # Find the end of this footprint block
        depth = 0
        fp_end = fp_start
        for i in range(fp_start, len(content)):
            if content[i] == "(":
                depth += 1
            elif content[i] == ")":
                depth -= 1
            if depth == 0:
                fp_end = i
                break

        fp_block = content[fp_start:fp_end + 1]
        if "(model " in fp_block:
            skipped += 1
            continue

        # Look up the footprint in the library
        lib_path = find_footprint_library_path(fp_name)
        if lib_path is None:
            not_found.add(fp_name)
            continue

        model_block = extract_model_block(lib_path)
        if model_block is None:
            continue

        # Insert model block before the closing ) of the footprint
        content = content[:fp_end] + "\n" + model_block + "\n\t" + content[fp_end:]
        added += 1

    # Fix model paths: replace ${KICAD_3DMODEL_DIR} refs for models that
    # only exist in our local fallback directory
    fixed = 0
    for model_match in re.finditer(r'\$\{KICAD_3DMODEL_DIR\}/([^"]+\.step)', content):
        rel_path = model_match.group(1)
        system_path = os.path.join("/usr/share/kicad/3dmodels", rel_path)
        local_path = os.path.join(LOCAL_3D_DIR, rel_path)
        if not os.path.exists(system_path) and os.path.exists(local_path):
            content = content.replace(
                f"${{KICAD_3DMODEL_DIR}}/{rel_path}",
                local_path,
            )
            fixed += 1

    with open(pcb_path, "w") as f:
        f.write(content)

    print(f"  Added {added} 3D models, {skipped} already had models")
    if fixed:
        print(f"  Fixed {fixed} model paths to use local fallbacks")
    if not_found:
        print(f"  Not found in library: {', '.join(sorted(not_found))}")

    return added


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: add_3d_models.py <pcb_file> [pcb_file2 ...]")
        sys.exit(1)

    for pcb in sys.argv[1:]:
        print(f"Adding 3D models to {pcb}...")
        add_models_to_pcb(pcb)

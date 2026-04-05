#!/usr/bin/env python3
"""Embed full footprint definitions from KiCad library into a PCB file.

The DesignGraph exports placeholder footprints (just ref + value). This
script replaces each placeholder with the full footprint from KiCad's
installed footprint library, preserving the component's position, reference,
value, and net assignments.

Usage:
    python3 embed_footprints.py hardware/kvm-carrier.kicad_pcb
"""
import os
import re
import sys
from pathlib import Path

FOOTPRINT_DIRS = [
    "/usr/share/kicad/footprints",
    os.path.expanduser("~/.local/share/kicad/footprints"),
]


def find_footprint_file(fp_name: str) -> str | None:
    """Find the .kicad_mod file for a footprint like 'Resistor_SMD:R_0402_1005Metric'."""
    if ":" not in fp_name:
        return None
    lib, name = fp_name.split(":", 1)
    for fp_dir in FOOTPRINT_DIRS:
        path = os.path.join(fp_dir, f"{lib}.pretty", f"{name}.kicad_mod")
        if os.path.exists(path):
            return path
    return None


def read_footprint_template(fp_path: str) -> str:
    """Read a .kicad_mod file and return its content."""
    with open(fp_path) as f:
        return f.read()


def embed_footprints_in_pcb(pcb_path: str) -> int:
    """Replace placeholder footprints with full library definitions.

    Preserves: position (at X Y R), Reference, Value, net assignments.
    """
    with open(pcb_path) as f:
        content = f.read()

    # Find all footprint blocks
    embedded = 0
    not_found = set()
    result_parts = []
    pos = 0

    for match in re.finditer(r'[ \t]+\(footprint "([^"]+)"', content):
        fp_name = match.group(1)
        fp_start = match.start()

        # Find end of this footprint block
        depth = 0
        fp_end = fp_start
        for i in range(fp_start, len(content)):
            if content[i] == '(':
                depth += 1
            elif content[i] == ')':
                depth -= 1
                if depth == 0:
                    fp_end = i + 1
                    break

        old_block = content[fp_start:fp_end]

        # Check if this is a placeholder (no pads) or already full
        if '(pad ' in old_block:
            continue  # Already has pads, skip

        # Extract position, reference, value from placeholder
        at_match = re.search(r'\(at ([\d.-]+) ([\d.-]+)(?: ([\d.-]+))?\)', old_block)
        ref_match = re.search(r'(?:"Reference"|reference)\s+"([^"]+)"', old_block)
        val_match = re.search(r'(?:"Value"|value)\s+"([^"]*)"', old_block)

        if not at_match or not ref_match:
            continue

        x, y = at_match.group(1), at_match.group(2)
        rot = at_match.group(3) or "0"
        ref = ref_match.group(1)
        val = val_match.group(1) if val_match else ""

        # Find the library footprint
        lib_path = find_footprint_file(fp_name)
        if not lib_path:
            not_found.add(fp_name)
            continue

        # Read the library footprint
        template = read_footprint_template(lib_path)

        # Modify the template:
        # Library .kicad_mod files don't have (at X Y) — they define footprints
        # at the origin. We need to INSERT position, layer, and update ref/value.

        # 1. Insert (at X Y R) and (layer "F.Cu") after the opening (footprint "..." line
        # The library file starts like: (footprint "name"\n  (version ...)\n
        # We insert position after the first line.
        first_newline = template.index("\n")
        position_line = f'\n\t\t(at {x} {y} {rot})\n\t\t(layer "F.Cu")'
        template = template[:first_newline] + position_line + template[first_newline:]

        # 2. Replace reference
        template = re.sub(
            r'("Reference"\s+)"[^"]*"',
            f'\\1"{ref}"',
            template,
        )
        template = re.sub(
            r'(reference\s+)"[^"]*"',
            f'\\1"{ref}"',
            template,
        )

        # 3. Replace value
        if val:
            template = re.sub(
                r'("Value"\s+)"[^"]*"',
                f'\\1"{val}"',
                template,
            )

        # 4. Add a leading tab for proper nesting
        template = "\t" + template.replace("\n", "\n\t").rstrip("\t")

        # Replace the old block with the full footprint
        result_parts.append(content[pos:fp_start])
        result_parts.append(template)
        pos = fp_end
        embedded += 1

    result_parts.append(content[pos:])
    content = "".join(result_parts)

    with open(pcb_path, "w") as f:
        f.write(content)

    if not_found:
        print(f"  Not found in library: {', '.join(sorted(not_found))}")
    return embedded


def main():
    if len(sys.argv) < 2:
        print("Usage: embed_footprints.py <pcb_file>")
        sys.exit(1)

    pcb_path = sys.argv[1]
    print(f"Embedding footprints in {pcb_path}...")
    count = embed_footprints_in_pcb(pcb_path)
    print(f"  Embedded {count} footprints from library")

    # Verify
    with open(pcb_path) as f:
        content = f.read()
    pads = content.count("(pad ")
    print(f"  Result: {pads} pads in PCB")


if __name__ == "__main__":
    main()

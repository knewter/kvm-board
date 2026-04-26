#!/usr/bin/env python3
"""Embed full footprint definitions from KiCad library into a PCB file.

The DesignGraph exports placeholder footprints (just ref + value). This
script replaces each placeholder with the full footprint from KiCad's
installed footprint library, preserving the component's position, reference,
value, and net assignments.

Usage:
    uv run scripts/kicad/embed_footprints.py hardware/kvm-carrier.kicad_pcb
"""
import argparse
import os
import re
import tomllib
from pathlib import Path

FOOTPRINT_DIRS = [
    "/usr/share/kicad/footprints",
    os.path.expanduser("~/.local/share/kicad/footprints"),
]
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DESIGN = ROOT / "hardware" / "design" / "kehvm.toml"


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


def load_model_overrides(design_path: str | Path = DEFAULT_DESIGN) -> dict[str, str]:
    """Load per-component 3D model overrides from the hierarchical TOML design.

    Model paths are written exactly as specified. Prefer PCB-relative paths
    for repo-local models, e.g. ``3dmodels/Connector_USB.../part.step``.
    """
    design = Path(design_path)
    if not design.exists():
        return {}

    def collect_components(toml_path: Path, alias: str | None = None) -> dict[str, str]:
        data = tomllib.loads(toml_path.read_text())
        overrides: dict[str, str] = {}
        for comp in data.get("component", []):
            ref = comp.get("ref")
            model = comp.get("model")
            if not ref or not model:
                continue
            overrides[ref] = model
            if alias:
                overrides[f"{alias}.{ref}"] = model
        return overrides

    overrides = collect_components(design)
    imports = tomllib.loads(design.read_text()).get("imports", {})
    for alias, rel_path in imports.items():
        sub_path = design.parent / rel_path
        if sub_path.exists():
            overrides.update(collect_components(sub_path, alias))
    return overrides


def replace_or_insert_model_block(footprint: str, model_path: str) -> str:
    """Replace a footprint's 3D model path, or add a minimal model block."""
    if "(model " in footprint:
        return re.sub(r'\(model\s+"[^"]+"', f'(model "{model_path}"', footprint, count=1)

    insert_at = footprint.rfind(")")
    if insert_at < 0:
        return footprint
    model_block = f"""\t(model "{model_path}"
\t\t(offset
\t\t\t(xyz 0 0 0)
\t\t)
\t\t(scale
\t\t\t(xyz 1 1 1)
\t\t)
\t\t(rotate
\t\t\t(xyz 0 0 0)
\t\t)
\t)
"""
    return footprint[:insert_at] + model_block + footprint[insert_at:]


def apply_model_overrides_to_pcb(
    pcb_path: str,
    model_overrides: dict[str, str] | None = None,
) -> int:
    """Apply TOML-declared 3D model overrides to existing footprint blocks."""
    overrides = model_overrides if model_overrides is not None else load_model_overrides()
    if not overrides:
        return 0

    with open(pcb_path) as f:
        content = f.read()

    updated = 0
    result_parts = []
    pos = 0

    for match in re.finditer(r'[ \t]+\(footprint "([^"]+)"', content):
        fp_start = match.start()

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

        block = content[fp_start:fp_end]
        ref_match = re.search(r'(?:"Reference"|reference)\s+"([^"]+)"', block)
        if not ref_match:
            continue

        ref = ref_match.group(1)
        model = overrides.get(ref)
        if not model:
            continue

        new_block = replace_or_insert_model_block(block, model)
        if new_block != block:
            result_parts.append(content[pos:fp_start])
            result_parts.append(new_block)
            pos = fp_end
            updated += 1

    if updated:
        result_parts.append(content[pos:])
        with open(pcb_path, "w") as f:
            f.write("".join(result_parts))

    return updated


def embed_footprints_in_pcb(
    pcb_path: str,
    model_overrides: dict[str, str] | None = None,
) -> int:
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

        # 4. Apply source-declared 3D model override before nesting.
        if model_overrides and ref in model_overrides:
            template = replace_or_insert_model_block(template, model_overrides[ref])

        # 5. Add a leading tab for proper nesting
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb_file")
    parser.add_argument(
        "--design",
        default=str(DEFAULT_DESIGN),
        help="Hierarchical board TOML used for component model overrides",
    )
    parser.add_argument(
        "--apply-model-overrides-only",
        action="store_true",
        help="Do not embed placeholders; only update model paths on existing footprints",
    )
    args = parser.parse_args()

    pcb_path = args.pcb_file
    model_overrides = load_model_overrides(args.design)
    print(f"Embedding footprints in {pcb_path}...")
    count = 0
    if not args.apply_model_overrides_only:
        count = embed_footprints_in_pcb(pcb_path, model_overrides)
        print(f"  Embedded {count} footprints from library")
    updated_models = apply_model_overrides_to_pcb(pcb_path, model_overrides)
    if updated_models:
        print(f"  Applied {updated_models} source-declared 3D model overrides")

    # Verify
    with open(pcb_path) as f:
        content = f.read()
    pads = content.count("(pad ")
    print(f"  Result: {pads} pads in PCB")


if __name__ == "__main__":
    main()

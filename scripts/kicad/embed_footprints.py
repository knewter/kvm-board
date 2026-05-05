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
import uuid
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


def _rewrite_instance_uuids(footprint: str, ref: str) -> str:
    """Make library-template UUIDs unique for this footprint instance.

    KiCad library footprints carry stable UUIDs for pads, properties, and
    drawing primitives. If we embed the same template multiple times without
    rewriting them, different component instances share pad UUIDs and KiCad's
    DRC/connectivity report can point at the wrong pad. Derive deterministic
    per-instance UUIDs from the reference plus the template UUID.
    """

    counter = 0

    def repl(match: re.Match[str]) -> str:
        nonlocal counter
        counter += 1
        old_uuid = match.group(1)
        new_uuid = uuid.uuid5(uuid.NAMESPACE_URL, f"kvm-board:{ref}:{counter}:{old_uuid}")
        return f'(uuid "{new_uuid}")'

    return re.sub(r'\(uuid\s+"([0-9a-fA-F-]+)"\)', repl, footprint)


def apply_model_overrides_to_pcb(
    pcb_path: str,
    model_overrides: dict[str, str] | None = None,
) -> int:
    """Apply TOML-declared 3D model overrides to existing footprint blocks.

    Uses PCBEditor to enumerate footprints structurally (by reference)
    and locate each footprint's source block by UUID. The model-block
    rewrite itself stays as `replace_or_insert_model_block`, which does
    bounded textual editing on the footprint block — no need to migrate
    that to sexpr because it's a single-`(model …)` substitution and
    the regex is well-anchored.
    """
    from pcb_editor import PCBEditor, _find_matching_close

    overrides = model_overrides if model_overrides is not None else load_model_overrides()
    if not overrides:
        return 0

    editor = PCBEditor(pcb_path)
    content = editor._content
    fps_by_ref: dict[str, str] = {
        fp.reference_field.text.value: fp._uuid for fp in editor.get_footprints()
    }

    # Sort hits by file offset so single-pass surgery doesn't need
    # multi-pass index updates.
    edits: list[tuple[int, int, str]] = []
    for ref, model in overrides.items():
        uid = fps_by_ref.get(ref)
        if not uid:
            continue
        uuid_pos = content.find(f'(uuid "{uid}")')
        if uuid_pos < 0:
            continue
        fp_start = content.rfind("(footprint ", 0, uuid_pos)
        if fp_start < 0:
            continue
        fp_end = _find_matching_close(content, fp_start) + 1
        block = content[fp_start:fp_end]
        new_block = replace_or_insert_model_block(block, model)
        if new_block != block:
            edits.append((fp_start, fp_end, new_block))

    if not edits:
        return 0

    edits.sort(key=lambda e: e[0])
    out_parts: list[str] = []
    cursor = 0
    for start, end, new in edits:
        out_parts.append(content[cursor:start])
        out_parts.append(new)
        cursor = end
    out_parts.append(content[cursor:])
    with open(pcb_path, "w") as f:
        f.write("".join(out_parts))
    return len(edits)


def embed_footprints_in_pcb(
    pcb_path: str,
    model_overrides: dict[str, str] | None = None,
) -> int:
    """Replace placeholder footprints with full library definitions.

    Preserves: position (at X Y R), Reference, Value, net assignments.

    Iteration uses PCBEditor.get_footprints() so the placeholder check
    (`fp._pads == []`), reference, value, and position come from the
    parsed sexpr tree rather than the prior regex pile (which had a
    `(at ...)` extractor vulnerable to picking up a property's nested
    at instead of the footprint's own placement).
    """
    from pcb_editor import PCBEditor, _find_matching_close

    editor = PCBEditor(pcb_path)
    content = editor._content

    # Plan all edits up-front so the file rewrite happens in a single
    # pass. Spans are taken before any mutation; subsequent edits are
    # offset by previously-applied length deltas.
    edits: list[tuple[int, int, str]] = []
    not_found: set[str] = set()
    embedded = 0

    for fp in editor.get_footprints():
        # A placeholder footprint has no pads — get_footprints returns
        # _pads = [] in that case (it walks the parsed (pad …) children).
        if fp._pads:
            continue

        fp_name = fp._footprint_name
        ref = fp.reference_field.text.value
        x_str = _fmt_coord(fp.position.x_mm)
        y_str = _fmt_coord(fp.position.y_mm)
        rot_str = _fmt_coord(fp.orientation.degrees)

        # Value: PCBEditor doesn't currently expose property "Value", so
        # pull it via a small structural scan of the footprint block.
        # We anchor by UUID (set by the placeholder writer) and use
        # _find_matching_close for span tracking.
        if not fp._uuid:
            continue
        uuid_pos = content.find(f'(uuid "{fp._uuid}")')
        if uuid_pos < 0:
            continue
        fp_start = content.rfind("(footprint ", 0, uuid_pos)
        if fp_start < 0:
            continue
        fp_end = _find_matching_close(content, fp_start) + 1
        old_block = content[fp_start:fp_end]
        val = _extract_property_value(old_block, "Value")

        lib_path = find_footprint_file(fp_name)
        if not lib_path:
            not_found.add(fp_name)
            continue

        template = read_footprint_template(lib_path)

        # Customise the library template with this instance's data.
        # The .kicad_mod regex substitutions remain — they're bounded
        # one-shot replacements on a known well-formed library file
        # (the property "Reference" / "Value" pattern is part of the
        # documented .kicad_mod schema and won't appear elsewhere).
        first_newline = template.index("\n")
        position_line = f'\n\t\t(at {x_str} {y_str} {rot_str})\n\t\t(layer "F.Cu")'
        template = template[:first_newline] + position_line + template[first_newline:]
        template = re.sub(
            r'("Reference"\s+)"[^"]*"', f'\\1"{ref}"', template,
        )
        template = re.sub(
            r'(reference\s+)"[^"]*"', f'\\1"{ref}"', template,
        )
        # Move per-footprint Reference text off F.SilkS so it doesn't
        # generate silk_overlap / silk_over_copper DRC warnings against
        # adjacent footprint silk segments and pads. The schematic still
        # carries the ref designator; on the physical board, the silk
        # ref is cosmetic. F.Fab keeps it visible in CAD without printing.
        template = _move_reference_to_fab(template)
        if val:
            template = re.sub(
                r'("Value"\s+)"[^"]*"', f'\\1"{val}"', template,
            )
        if model_overrides and ref in model_overrides:
            template = replace_or_insert_model_block(template, model_overrides[ref])
        template = _rewrite_instance_uuids(template, ref)

        # Add a leading tab for proper nesting in the PCB file.
        template = "\t" + template.replace("\n", "\n\t").rstrip("\t")
        edits.append((fp_start, fp_end, template))
        embedded += 1

    if edits:
        edits.sort(key=lambda e: e[0])
        out_parts: list[str] = []
        cursor = 0
        for start, end, new in edits:
            out_parts.append(content[cursor:start])
            out_parts.append(new)
            cursor = end
        out_parts.append(content[cursor:])
        with open(pcb_path, "w") as f:
            f.write("".join(out_parts))

    if not_found:
        print(f"  Not found in library: {', '.join(sorted(not_found))}")
    return embedded


def _fmt_coord(value: float) -> str:
    """Format a coordinate with up to 6 decimal places, trimming trailing
    zeros. Matches the placeholder writer's expected style for at fields.
    """
    s = f"{value:.6f}".rstrip("0").rstrip(".")
    return s if s else "0"


def _move_reference_to_fab(template: str) -> str:
    """Rewrite the layer of the ``(property "Reference" …)`` block from
    F.SilkS to F.Fab.

    Operates on a single .kicad_mod-style footprint template. Locates the
    Reference property's span via paren matching (so any nested at /
    effects don't trick a regex-only approach), then replaces the first
    ``(layer "F.SilkS")`` occurrence inside that span. If the property
    isn't found or already targets a non-silk layer, returns the template
    unchanged.
    """
    from pcb_editor import _find_matching_close

    marker = '(property "Reference"'
    start = template.find(marker)
    if start < 0:
        return template
    end = _find_matching_close(template, start) + 1
    block = template[start:end]
    new_block = block.replace('(layer "F.SilkS")', '(layer "F.Fab")', 1)
    if new_block == block:
        return template
    return template[:start] + new_block + template[end:]


def _extract_property_value(block: str, key: str) -> str:
    """Find `(property "<key>" "<value>" …)` in a footprint block via sexpr
    walk and return value, or empty string if missing.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed
    try:
        tree = parse_sexpr_typed(block)
    except ValueError:
        return ""
    if not (isinstance(tree, list) and tree
            and isinstance(tree[0], Symbol) and tree[0].name == "footprint"):
        return ""
    for child in tree[2:]:
        if (isinstance(child, list) and len(child) >= 3
                and isinstance(child[0], Symbol) and child[0].name == "property"
                and isinstance(child[1], str) and child[1] == key
                and isinstance(child[2], str)):
            return child[2]
    return ""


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

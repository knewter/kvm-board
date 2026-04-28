#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Sync PCB pad net assignments from schematic netlists.

Reads all .kicad_sch files, extracts pin→net mappings, and updates
the .kicad_pcb file's pad net assignments to match.

No KiCad instance needed — pure file manipulation.

Usage:
    python sync_netlist.py hardware/kvm-carrier.kicad_pcb
"""
import os
import re
import sys
from pathlib import Path


def extract_netlist_from_schematics(sch_dir: Path) -> dict:
    """Build component_ref:pin → net_name mapping from all schematics.

    Returns: {("J8", "A6"): "USB_UP_DP", ("R1", "1"): "USB_CC1", ...}
    """
    # This is complex because KiCad schematics don't have explicit netlist tables.
    # Nets are implicit: if a wire connects a pin to a global_label or power symbol,
    # the pin is on that net.
    #
    # For now, use kicad-cli to export the netlist:
    pass


def parse_netlist_export_text(content: str) -> dict:
    """Parse a kicad-cli netlist export blob into {(ref, pin): net_name}.

    The export schema:
        (export
          ...
          (nets
            (net (code "N") (name "NAME")
              (node (ref "R") (pin "P") ...) ...) ...))

    Walks the parsed tree so child order doesn't matter (`(name ...)`
    can come before `(code ...)`), parenthesised characters inside
    quoted net names like `unconnected-(R1-Pad1)` don't break the
    scan, and a substring-match for `(nets` doesn't get confused with
    other tags that happen to share that prefix.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return {}
    if not isinstance(tree, list):
        return {}

    nets_node = None
    for child in tree[1:]:  # skip (export ...) head
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "nets"):
            nets_node = child
            break
    if nets_node is None:
        return {}

    pin_to_net: dict[tuple[str, str], str] = {}
    for net in nets_node[1:]:
        if not (isinstance(net, list) and net
                and isinstance(net[0], Symbol) and net[0].name == "net"):
            continue
        net_name = None
        nodes: list[list] = []
        for child in net[1:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name == "name" and len(child) >= 2 and isinstance(child[1], str):
                net_name = child[1]
            elif tag.name == "node":
                nodes.append(child)
        if not net_name:
            continue
        for node in nodes:
            ref = pin = None
            for c in node[1:]:
                if not isinstance(c, list) or not c:
                    continue
                ct = c[0]
                if not isinstance(ct, Symbol):
                    continue
                if ct.name == "ref" and len(c) >= 2 and isinstance(c[1], str):
                    ref = c[1]
                elif ct.name == "pin" and len(c) >= 2 and isinstance(c[1], str):
                    pin = c[1]
            if ref and pin:
                pin_to_net[(ref, pin)] = net_name
    return pin_to_net


def extract_netlist_via_kicad_cli(sch_path: Path) -> dict:
    """Use kicad-cli to export netlist and parse S-expression format.

    Returns: {("J8", "A6"): "USB_UP_DP", ...}
    """
    import subprocess
    import tempfile

    netlist_path = Path(tempfile.mktemp(suffix=".net"))
    result = subprocess.run([
        "kicad-cli", "sch", "export", "netlist",
        str(sch_path),
        "--output", str(netlist_path),
    ], capture_output=True, text=True)

    if result.returncode != 0 or not netlist_path.exists():
        print(f"  ERROR: kicad-cli netlist export failed: {result.stderr}")
        return {}

    content = netlist_path.read_text()
    netlist_path.unlink(missing_ok=True)
    return parse_netlist_export_text(content)


def update_pcb_nets(pcb_path: Path, pin_to_net: dict) -> int:
    """Update pad net assignments in a .kicad_pcb file.

    Strategy: find each footprint's reference, then within that footprint
    find pad blocks with (net "...") and replace the net name.

    Pads without a TOML net assignment are given a synthetic singleton net
    name `unconnected-(<ref>-Pad<n>)`, matching KiCad pcbnew's native behavior
    for NC pads. Without this, KiCad DRC reports them as `<no net>` and flags
    any nearby trace as a false short.

    Returns number of pads updated.
    """
    with open(pcb_path) as f:
        lines = f.readlines()

    updated = 0
    n_tagged = 0
    n_synthetic = 0
    current_ref = None

    i = 0
    while i < len(lines):
        line = lines[i]
        # Track which component we're in (handles both "R1" and "pwr.R1")
        ref_match = re.search(r'"Reference"\s+"([^"]+)"', line)
        if not ref_match:
            ref_match = re.search(r'reference\s+"([^"]+)"', line)
        if ref_match:
            current_ref = ref_match.group(1)

        # Track pad name
        pad_match = re.match(r'\s+\(pad "([^"]+)"', line)
        if pad_match and current_ref:
            current_pad = pad_match.group(1)
            # Try full ref first, then strip subcircuit prefix (pwr.R1 → R1)
            correct_net = pin_to_net.get((current_ref, current_pad))
            if not correct_net and "." in current_ref:
                bare_ref = current_ref.rsplit(".", 1)[1]
                correct_net = pin_to_net.get((bare_ref, current_pad))

            is_synthetic = False
            if not correct_net:
                # No TOML net — assign a synthetic singleton net so KiCad
                # DRC doesn't flag nearby traces as shorts to <no net>.
                # Sanitize ref (replace '.' with '_') so net names stay parseable.
                safe_ref = current_ref.replace(".", "_")
                correct_net = f"unconnected-({safe_ref}-Pad{current_pad})"
                is_synthetic = True

            # Look ahead for existing (net "...") or the closing ) of the pad
            for j in range(i + 1, min(i + 20, len(lines))):
                net_match = re.match(r'(\s+)\(net "([^"]*)"\)', lines[j])
                if net_match:
                    old_net = net_match.group(2)
                    if correct_net != old_net:
                        indent = net_match.group(1)
                        lines[j] = f'{indent}(net "{correct_net}")\n'
                        updated += 1
                    if is_synthetic:
                        n_synthetic += 1
                    else:
                        n_tagged += 1
                    break
                # If we hit closing ) of the pad block, insert net before it
                if lines[j].strip() == ')':
                    indent = re.match(r'(\s*)', lines[j]).group(1)
                    lines.insert(j, f'{indent}\t(net "{correct_net}")\n')
                    updated += 1
                    if is_synthetic:
                        n_synthetic += 1
                    else:
                        n_tagged += 1
                    break
                # Stop if we hit another pad
                if re.match(r'\s+\(pad ', lines[j]):
                    break
        i += 1

    with open(pcb_path, "w") as f:
        f.writelines(lines)

    print(f"  Assigned {n_tagged} named nets, {n_synthetic} synthetic singleton nets for NC pads")
    return updated


def main():
    if len(sys.argv) < 2:
        print("Usage: sync_netlist.py <pcb_file>")
        sys.exit(1)

    pcb_path = Path(sys.argv[1])
    if not pcb_path.exists():
        print(f"ERROR: {pcb_path} not found")
        sys.exit(1)

    # Find the root schematic
    sch_path = pcb_path.with_suffix(".kicad_sch")
    if not sch_path.exists():
        # Try finding it by name
        sch_path = pcb_path.parent / (pcb_path.stem.replace("-routed", "").replace("-fanout", "") + ".kicad_sch")
    if not sch_path.exists():
        print(f"ERROR: Schematic not found: {sch_path}")
        sys.exit(1)

    print(f"Syncing netlist: {sch_path} → {pcb_path}")

    # Extract netlist from schematic
    pin_to_net = extract_netlist_via_kicad_cli(sch_path)
    if not pin_to_net:
        print("ERROR: No pin-to-net mappings extracted")
        sys.exit(1)
    print(f"  Extracted {len(pin_to_net)} pin-to-net mappings")

    # Show some mappings for J8
    j8_pins = {k: v for k, v in pin_to_net.items() if k[0] == "J8"}
    if j8_pins:
        print(f"  J8 nets: {len(j8_pins)} pins")
        for (ref, pin), net in sorted(j8_pins.items()):
            print(f"    J8.{pin} → {net}")

    # Update PCB
    updated = update_pcb_nets(pcb_path, pin_to_net)
    print(f"  Updated {updated} pad net assignments")


if __name__ == "__main__":
    main()

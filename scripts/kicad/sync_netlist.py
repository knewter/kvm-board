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

    For each pad, look up its (ref, pad_number) in `pin_to_net`. If
    found, set that pad's net to the matching name. Otherwise assign
    a synthetic singleton net `unconnected-(<ref>-Pad<n>)` so KiCad
    DRC doesn't report the pad as `<no net>` (which would flag any
    nearby trace as a false short).

    Hierarchical references like `pwr.R1` first try the full ref, then
    fall back to the bare leaf (`R1`).

    Returns number of pads updated.
    """
    from pcb_editor import PCBEditor

    editor = PCBEditor(str(pcb_path))
    updated = 0
    n_tagged = 0
    n_synthetic = 0

    for fp in editor.get_footprints():
        ref = fp.reference_field.text.value
        for pad in fp._pads:
            pad_num = pad.number
            correct_net = pin_to_net.get((ref, pad_num))
            if not correct_net and "." in ref:
                bare_ref = ref.rsplit(".", 1)[1]
                correct_net = pin_to_net.get((bare_ref, pad_num))

            is_synthetic = False
            if not correct_net:
                safe_ref = ref.replace(".", "_")
                correct_net = f"unconnected-({safe_ref}-Pad{pad_num})"
                is_synthetic = True

            old_net = pad.net_name
            editor.set_pad_net(fp._uuid, pad_num, correct_net, reference=ref)
            if old_net != correct_net:
                updated += 1
            if is_synthetic:
                n_synthetic += 1
            else:
                n_tagged += 1

    editor.save()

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

#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Finalize a Rust-pipeline PCB for real DRC.

The Rust designgraph exporter writes placeholder footprints (no pads).
This script:
  1. Embeds full footprints from the KiCad library (adds pads)
  2. Syncs pad net assignments from the design TOML
  3. Adds copper pour zones (GND on F.Cu/B.Cu/In1.Cu, +3V3 on In2.Cu)

Usage:
    python pcb_finalize.py <pcb_path> <design_toml>
"""
import os
import re
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent

# Import helpers from sibling scripts
sys.path.insert(0, str(SCRIPT_DIR))
from embed_footprints import embed_footprints_in_pcb
from board_config import BoardConfig


def extract_netlist_from_toml(design_path: Path) -> dict[tuple[str, str], str]:
    """Build pin-to-net mapping directly from design TOML.

    Returns {(component_ref, pin_number): net_name}.
    """
    import tomllib

    with open(design_path, "rb") as f:
        board = tomllib.load(f)

    pin_to_net: dict[tuple[str, str], str] = {}

    for alias, rel in board.get("imports", {}).items():
        sub_path = design_path.parent / rel
        if not sub_path.exists():
            continue
        with open(sub_path, "rb") as f:
            sub = tomllib.load(f)

        ports = sub.get("ports", {})
        for net_def in sub.get("net", []):
            net_name = net_def["name"]
            port = net_def.get("port")
            resolved = ports.get(port, port) if port else f"/{alias}/{net_name}"

            for pin_ref in net_def.get("pins", []):
                parts = pin_ref.rsplit(".", 1)
                if len(parts) == 2:
                    pin_to_net[(parts[0], parts[1])] = resolved

    for net_def in board.get("net", []):
        net_name = net_def["name"]
        for pin_ref in net_def.get("pins", []):
            parts = pin_ref.rsplit(".", 1)
            if len(parts) == 2:
                pin_to_net[(parts[0], parts[1])] = net_name

    return pin_to_net


def sync_pad_nets(pcb_path: Path, pin_to_net: dict) -> int:
    """Assign net names to pads in the PCB based on pin_to_net mapping.

    Uses the same logic as sync_netlist.py's update_pcb_nets but works
    with TOML-derived mappings (no kicad-cli dependency).
    """
    with open(pcb_path) as f:
        lines = f.readlines()

    updated = 0
    n_tagged = 0
    n_synthetic = 0
    current_ref = None

    # First, collect all declared net names from the PCB
    declared_nets = set()
    for line in lines:
        m = re.match(r'\s+\(net \d+ "([^"]+)"\)', line)
        if m:
            declared_nets.add(m.group(1))

    # Also collect nets we need to add
    nets_to_add = set()

    i = 0
    while i < len(lines):
        line = lines[i]

        ref_match = re.search(r'"Reference"\s+"([^"]+)"', line)
        if not ref_match:
            ref_match = re.search(r'reference\s+"([^"]+)"', line)
        if ref_match:
            current_ref = ref_match.group(1)

        pad_match = re.match(r'\s+\(pad "([^"]+)"', line)
        if pad_match and current_ref:
            current_pad = pad_match.group(1)
            # Try full ref first, then strip subcircuit prefix
            correct_net = pin_to_net.get((current_ref, current_pad))
            if not correct_net and "." in current_ref:
                bare_ref = current_ref.rsplit(".", 1)[1]
                correct_net = pin_to_net.get((bare_ref, current_pad))

            is_synthetic = False
            if not correct_net:
                safe_ref = current_ref.replace(".", "_")
                correct_net = f"unconnected-({safe_ref}-Pad{current_pad})"
                is_synthetic = True

            if correct_net not in declared_nets:
                nets_to_add.add(correct_net)

            # Look ahead for existing (net ...) or the closing ) of the pad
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
                if lines[j].strip() == ')':
                    indent = re.match(r'(\s*)', lines[j]).group(1)
                    lines.insert(j, f'{indent}\t(net "{correct_net}")\n')
                    updated += 1
                    if is_synthetic:
                        n_synthetic += 1
                    else:
                        n_tagged += 1
                    break
                if re.match(r'\s+\(pad ', lines[j]):
                    break
        i += 1

    # Add missing net declarations after the last existing (net ...) line
    if nets_to_add:
        # Find the highest existing net number
        max_net = 0
        last_net_line = 0
        for idx, line in enumerate(lines):
            m = re.match(r'\s+\(net (\d+) "', line)
            if m:
                max_net = max(max_net, int(m.group(1)))
                last_net_line = idx

        new_net_lines = []
        for k, net_name in enumerate(sorted(nets_to_add), start=max_net + 1):
            new_net_lines.append(f'  (net {k} "{net_name}")\n')

        # Insert after the last net declaration
        for nl in reversed(new_net_lines):
            lines.insert(last_net_line + 1, nl)

    with open(pcb_path, "w") as f:
        f.writelines(lines)

    print(f"  Net sync: {n_tagged} named, {n_synthetic} synthetic, {len(nets_to_add)} nets added")
    return updated


def add_zones(pcb_path: Path, cfg: "BoardConfig") -> None:
    """Add copper pour zones for GND + every plane-backed net in the stackup."""
    with open(pcb_path) as f:
        content = f.read()

    # Skip if zones already present
    if "(zone " in content:
        print("  Zones: already present, skipping")
        return

    net_nums = {}
    for m in re.finditer(r'^\s+\(net (\d+) "([^"]+)"\)', content, re.MULTILINE):
        net_nums[m.group(2)] = int(m.group(1))

    # Derive zone boundaries from the actual Edge.Cuts board outline in the PCB
    # rather than the BoardConfig origin, which may not match the placement
    # coordinate system.
    edge_xs, edge_ys = [], []
    for m in re.finditer(
        r'\(gr_line\s+\(start\s+([\d.e+-]+)\s+([\d.e+-]+)\)\s+\(end\s+([\d.e+-]+)\s+([\d.e+-]+)\).*?Edge\.Cuts',
        content,
    ):
        edge_xs.extend([float(m.group(1)), float(m.group(3))])
        edge_ys.extend([float(m.group(2)), float(m.group(4))])

    if edge_xs:
        x1, y1 = min(edge_xs), min(edge_ys)
        x2, y2 = max(edge_xs), max(edge_ys)
    else:
        # Fallback: use config
        ox, oy = cfg.origin_x, cfg.origin_y
        x1, y1 = ox, oy
        x2, y2 = ox + cfg.width, oy + cfg.height
    margin = 0.3

    zones = []
    # Pour GND on both outer signal layers unconditionally (ground fill).
    # Every other plane-backed net gets a pour on exactly the stackup layer
    # it was declared on — so +1V2 on In4.Cu gets poured, not just GND/+3V3.
    # Without this, microvia drops into a bare layer and KiCad sees anchor
    # stubs as unconnected from the rest of the net.
    plane_by_net: dict[str, list[str]] = {"GND": ["F.Cu", "B.Cu"]}
    for layer_name, layer_info in cfg.stackup.items():
        if isinstance(layer_info, dict):
            net = layer_info.get("net")
            if net:
                plane_by_net.setdefault(net, []).append(layer_name)

    for net_name, layers in sorted(plane_by_net.items()):
        net_num = net_nums.get(net_name, 0)
        if net_num == 0 and net_name != "GND":
            print(f"  warning: zone net {net_name} not found in PCB — skipping pour")
            continue
        priority = 0 if net_name == "GND" else 1
        for layer in layers:
            zones.append(f'''  (zone (net {net_num}) (net_name "{net_name}") (layer "{layer}") (hatch edge 0.5)
    (priority {priority})
    (connect_pads (clearance 0.15))
    (min_thickness 0.1)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.25))
    (polygon (pts
      (xy {x1+margin} {y1+margin}) (xy {x2-margin} {y1+margin})
      (xy {x2-margin} {y2-margin}) (xy {x1+margin} {y2-margin})
    ))
  )''')

    zone_text = "\n".join(zones)
    last_paren = content.rfind(")")
    if last_paren >= 0:
        content = content[:last_paren] + "\n" + zone_text + "\n)\n"

    with open(pcb_path, "w") as f:
        f.write(content)

    print(f"  Zones: {len(zones)} copper pours added")


def main():
    if len(sys.argv) < 3:
        print("Usage: pcb_finalize.py <pcb_path> <design_toml>")
        sys.exit(1)

    pcb_path = Path(sys.argv[1])
    design_path = Path(sys.argv[2])

    if not pcb_path.exists():
        print(f"ERROR: PCB not found: {pcb_path}")
        sys.exit(1)
    if not design_path.exists():
        print(f"ERROR: Design TOML not found: {design_path}")
        sys.exit(1)

    print(f"Finalizing {pcb_path} with {design_path}...")

    # Count pads before
    with open(pcb_path) as f:
        before = f.read().count("(pad ")

    # 1. Embed footprints from KiCad library
    print("  Step 1: Embedding footprints...")
    count = embed_footprints_in_pcb(str(pcb_path))
    print(f"  Embedded {count} footprints")

    # Count pads after embedding
    with open(pcb_path) as f:
        after = f.read().count("(pad ")
    print(f"  Pads: {before} → {after}")

    # 2. Sync pad nets from TOML
    print("  Step 2: Syncing pad nets...")
    pin_to_net = extract_netlist_from_toml(design_path)
    print(f"  Extracted {len(pin_to_net)} pin-to-net mappings from TOML")
    sync_pad_nets(pcb_path, pin_to_net)

    # 3. Add copper zones
    print("  Step 3: Adding copper zones...")
    constraints_path = design_path.parent.parent / "constraints.toml"
    cfg = BoardConfig.from_toml(str(design_path),
                                str(constraints_path) if constraints_path.exists() else None)
    add_zones(pcb_path, cfg)

    # Final summary
    with open(pcb_path) as f:
        content = f.read()
    final_pads = content.count("(pad ")
    final_zones = content.count("(zone ")
    final_nets = len(re.findall(r'\(net \d+ "', content))
    print(f"\nFinalized: {final_pads} pads, {final_zones} zones, {final_nets} nets")


if __name__ == "__main__":
    main()

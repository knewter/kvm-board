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
    """Assign net names to pads from `pin_to_net` mapping.

    Iterates footprints and pads through PCBEditor (cycles 4 + 9), then
    inserts top-level (net N "name") declarations for any pad-net that
    wasn't already declared. KiCad requires every pad-referenced net to
    have a top-level entry for the netlist to be well-formed.
    """
    from pcb_editor import PCBEditor

    editor = PCBEditor(str(pcb_path))
    declared_nets = {n.name for n in editor.get_nets()}
    pad_nets_used: set[str] = set()
    n_tagged = 0
    n_synthetic = 0
    updated = 0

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
            pad_nets_used.add(correct_net)
            if is_synthetic:
                n_synthetic += 1
            else:
                n_tagged += 1

    # Top-level net declarations: append (net N "name") for each pad-net
    # that wasn't already declared. We need a numeric id; pick the next
    # available integer above the current max.
    declared_ids = {n.id for n in editor.get_nets()}
    max_id = max(declared_ids, default=0)
    nets_to_add = sorted(pad_nets_used - declared_nets)
    if nets_to_add:
        new_decls: list[str] = []
        next_id = max_id + 1
        for name in nets_to_add:
            new_decls.append(f'\t(net {next_id} "{name}")\n')
            next_id += 1
        # Insert after the last existing top-level (net …) — find its
        # source span by structural lookup.
        anchor = _last_top_level_net_close(editor._content)
        if anchor < 0:
            # No existing nets — append before the file's final ')'
            anchor = editor._content.rfind(")")
        editor._content = (
            editor._content[:anchor]
            + "\n"
            + "".join(new_decls).rstrip()
            + editor._content[anchor:]
        )

    editor.save()
    print(f"  Net sync: {n_tagged} named, {n_synthetic} synthetic, {len(nets_to_add)} nets added")
    return updated


def _last_top_level_net_close(content: str) -> int:
    """Return the index PAST the closing `)` of the last top-level
    `(net … "…")` declaration, or -1 if none exist.

    Walks paren depth so depth-2 (net …) inside footprints/pads/zones
    don't count as top-level matches.
    """
    depth = 0
    i = 0
    n = len(content)
    last = -1
    while i < n:
        c = content[i]
        if c == '"':
            i += 1
            while i < n and content[i] != '"':
                if content[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    i += 1
            i += 1
            continue
        if c == '(':
            j = i + 1
            while j < n and content[j] not in " \t\n\r()\"":
                j += 1
            tag = content[i + 1:j]
            depth += 1
            if depth == 2 and tag == "net":
                close = _find_matching_close_local(content, i)
                last = close + 1
                i = close + 1
                depth -= 1
                continue
            i += 1
        elif c == ')':
            depth -= 1
            i += 1
        else:
            i += 1
    return last


def _find_matching_close_local(content: str, start: int) -> int:
    depth = 0
    i = start
    n = len(content)
    while i < n:
        c = content[i]
        if c == '"':
            i += 1
            while i < n and content[i] != '"':
                if content[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    i += 1
            i += 1
            continue
        if c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return n


def add_zones(pcb_path: Path, cfg: "BoardConfig") -> None:
    """Add copper pour zones for GND + every plane-backed net in the stackup."""
    from pcb_editor import PCBEditor
    from add_cartouche import board_extents

    with open(pcb_path) as f:
        content = f.read()

    # Skip if zones already present (any structural zone, including those
    # nested in groups would still indicate the file is finalized).
    if "(zone " in content:
        print("  Zones: already present, skipping")
        return

    editor = PCBEditor(str(pcb_path))
    net_nums: dict[str, int] = {n.name: n.id for n in editor.get_nets()}

    # Derive zone boundaries from the actual Edge.Cuts board outline.
    try:
        x1, x2_outline, y1, y2_outline = board_extents(content)
        x2, y2 = x2_outline, y2_outline
    except SystemExit:
        # board_extents raises when no Edge.Cuts; fall back to config.
        x1 = cfg.origin_x
        y1 = cfg.origin_y
        x2 = cfg.origin_x + cfg.width
        y2 = cfg.origin_y + cfg.height
    if x1 == 0.0 and x2 == 100.0 and y1 == 0.0 and y2 == 100.0:
        # board_extents fallback (no Edge.Cuts found) — use config instead.
        x1 = cfg.origin_x
        y1 = cfg.origin_y
        x2 = cfg.origin_x + cfg.width
        y2 = cfg.origin_y + cfg.height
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

    # Phantom-PCB guard: if embed_footprints_in_pcb silently skips every
    # footprint (as happened when the placeholder exporter forgot to emit
    # UUIDs), `after` stays 0 and the entire downstream pipeline still
    # runs to "completion" with 0/0 DRC because there are no pads to be
    # unconnected. Fail loudly here so this regression class gets caught
    # on the first run, not weeks later.
    if after == 0 and before == 0:
        raise SystemExit(
            f"FATAL: finalize embedded 0 pads (started with 0). "
            f"Either the placeholder exporter is broken (missing UUIDs?) "
            f"or every footprint is a placeholder with no library hit. "
            f"Refusing to produce a phantom PCB."
        )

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
    from pcb_editor import PCBEditor as _PE
    final_nets = len(_PE(str(pcb_path)).get_nets())
    print(f"\nFinalized: {final_pads} pads, {final_zones} zones, {final_nets} nets")


if __name__ == "__main__":
    main()

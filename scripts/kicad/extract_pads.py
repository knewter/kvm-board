#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Extract pad positions from a finalized .kicad_pcb + inject router metadata.

Usage:
    python extract_pads.py <pcb_path> <output_json> [design_toml] [constraints_toml]

The output JSON is consumed by the Rust router via --pad-positions,
or parsed directly by the pipeline orchestrator.

When design_toml and constraints_toml are provided, the script injects:
  - Power net rekeying: plane-backed nets become __pad_obstacle__<net>
  - __diff_pairs__: flattened [[p_net, n_net, gap], ...]
  - __bga_escape_clearance__: [[clearance_mm]]
  - __sibling_nets__: from extract_pad_positions() internals
"""
import json
import sys
import tomllib
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from fast_loop import extract_pad_positions


def _load_plane_nets(design_toml: Path) -> set[str]:
    """Derive plane-backed nets from the design TOML stackup.

    Stackup entries like "In2.Cu:GND" indicate a dedicated copper plane
    for that net. Only these nets get rekeyed to __pad_obstacle__.
    """
    try:
        with open(design_toml, "rb") as f:
            design = tomllib.load(f)
        plane_nets = set()
        for entry in design.get("board", {}).get("stackup", []):
            if ":" in entry:
                _, net = entry.split(":", 1)
                plane_nets.add(net.strip())
        return plane_nets
    except Exception as e:
        print(f"WARN: could not load design TOML for stackup: {e}", file=sys.stderr)
        return set()


def _load_constraints(constraints_toml: Path) -> dict:
    """Load net metadata from constraints.toml.

    Returns dict with keys: power_nets, diff_pairs, diff_pair_gap,
    bga_escape_clearance.
    """
    meta: dict = {
        "power_nets": set(),
        "diff_pairs": [],
        "diff_pair_gap": 0.15,
        "bga_escape_clearance": 0.09,
    }
    try:
        with open(constraints_toml, "rb") as f:
            ct = tomllib.load(f)

        # Power nets from [net_classes]
        nc = ct.get("net_classes", {})
        meta["power_nets"] = set(nc.get("power", []))

        # Diff pairs from [[diff_pairs]]
        for dp in ct.get("diff_pairs", []):
            meta["diff_pairs"].append(dp)

        # Default diff pair gap — from routing defaults or first step with diff_pair_gap
        rd = ct.get("routing", {}).get("defaults", {})
        default_dp_gap = rd.get("diff_pair_gap")
        if default_dp_gap is None:
            for step in ct.get("routing", {}).get("steps", []):
                if "diff_pair_gap" in step:
                    default_dp_gap = step["diff_pair_gap"]
                    break
        meta["diff_pair_gap"] = default_dp_gap if default_dp_gap is not None else 0.15

        # BGA escape clearance from [[routing.net_classes]]
        for _nc in ct.get("routing", {}).get("net_classes", []):
            if _nc.get("name") == "BGA_ESCAPE":
                meta["bga_escape_clearance"] = float(_nc.get("clearance", 0.09))
                break

    except Exception as e:
        print(f"WARN: could not load constraints TOML: {e}", file=sys.stderr)
    return meta


def main():
    if len(sys.argv) < 3:
        print("Usage: extract_pads.py <pcb_path> <output_json> [design_toml] [constraints_toml]",
              file=sys.stderr)
        sys.exit(1)

    pcb_path = sys.argv[1]
    output_json = sys.argv[2]
    design_toml = Path(sys.argv[3]) if len(sys.argv) > 3 else None
    constraints_toml = Path(sys.argv[4]) if len(sys.argv) > 4 else None

    # Derive plane nets from design stackup
    plane_nets: set[str] = set()
    if design_toml and design_toml.exists():
        plane_nets = _load_plane_nets(design_toml)
        if plane_nets:
            print(f"  plane nets from stackup: {sorted(plane_nets)}", file=sys.stderr)

    # Load constraints for power nets, diff pairs, BGA escape clearance
    power_nets: set[str] | None = None
    meta: dict = {}
    if constraints_toml and constraints_toml.exists():
        meta = _load_constraints(constraints_toml)
        power_nets = meta["power_nets"] if meta["power_nets"] else None

    # Extract pad positions with power/plane net awareness
    pad_pos = extract_pad_positions(
        pcb_path,
        power_nets=power_nets,
        plane_nets=plane_nets,
    )

    # Inject diff pair constraints:
    # [[p_net, n_net, gap_mm, allow_pad_swap, prefer_layer], ...]
    # `prefer_layer` (string or null): per-group layer override. When set,
    # both P and N nets of the group prefer this layer for long-traversal
    # routing (overrides the global diff_pair_inner_layer). Pairs stay
    # coupled within themselves; different groups can sit on different
    # layers to avoid corridor saturation.
    # `allow_pad_swap` is the per-group flag for TMDS-style P↔N pad swap
    # retry. 3-element and 4-element legacy forms are still accepted.
    if meta.get("diff_pairs"):
        default_gap = float(meta.get("diff_pair_gap", 0.15))
        flat_pairs = []
        for dp in meta["diff_pairs"]:
            pos = dp.get("positive", [])
            neg = dp.get("negative", [])
            gap = float(dp.get("gap", default_gap))
            allow_pad_swap = bool(dp.get("allow_pad_swap", False))
            prefer_layer = dp.get("prefer_layer")  # str or None
            for p, n in zip(pos, neg):
                flat_pairs.append([p, n, gap, allow_pad_swap, prefer_layer])
        if flat_pairs:
            pad_pos["__diff_pairs__"] = flat_pairs
            swap_count = sum(1 for entry in flat_pairs if entry[3])
            print(
                f"  diff pairs: {len(flat_pairs)} ({swap_count} pad-swap allowed)",
                file=sys.stderr,
            )

    # Inject BGA escape clearance override
    bga_escape = meta.get("bga_escape_clearance", 0.09)
    pad_pos["__bga_escape_clearance__"] = [[bga_escape]]

    with open(output_json, "w") as f:
        json.dump(pad_pos, f)

    # Summary to stderr
    routable = sum(1 for k in pad_pos if not k.startswith("__"))
    obstacle = sum(1 for k in pad_pos if k.startswith("__pad_obstacle__"))
    special = sum(1 for k in pad_pos if k.startswith("__") and not k.startswith("__pad_obstacle__"))
    print(f"  extracted {routable} routable nets, {obstacle} obstacle entries, "
          f"{special} metadata keys -> {output_json}", file=sys.stderr)


if __name__ == "__main__":
    main()

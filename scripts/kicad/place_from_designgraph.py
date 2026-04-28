"""Place components using DesignGraph as the sole data source.

No PCBEditor. No KiCad file parsing. DesignGraph provides:
- Component list with footprint names → sizes
- Net connectivity (pin refs) → wirelength optimization
- Constraints (edge, group, near, module) → placement rules

Outputs positions back into DesignGraph, which exports to KiCad.
"""
from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))

from designgraph_bridge import PlacerInput, footprint_size_mm
from board_config import BoardConfig
from placer.netlist import Netlist


def _pack_intervals_1d(
    items: list[tuple[int, float, float]],
    *,
    axis_min: float,
    axis_max: float,
    gap: float,
) -> dict[int, float]:
    """Pack fixed-edge component centers on one axis without overlap.

    Each item is ``(idx, desired_center, half_extent)``. The pass preserves
    order by desired position and only moves components along the constrained
    edge axis. If the requested gap cannot fit, it degrades to the largest
    non-negative gap that does fit rather than allowing overlap.
    """
    if not items:
        return {}
    ordered = sorted(items, key=lambda item: item[1])
    span = axis_max - axis_min
    total_width = sum(2.0 * half for _, _, half in ordered)
    if len(ordered) > 1:
        gap = min(gap, max(0.0, (span - total_width) / (len(ordered) - 1)))
    else:
        gap = 0.0

    centers = [
        max(axis_min + half, min(axis_max - half, desired))
        for _, desired, half in ordered
    ]

    for i in range(1, len(ordered)):
        _, _, prev_half = ordered[i - 1]
        _, _, half = ordered[i]
        centers[i] = max(centers[i], centers[i - 1] + prev_half + half + gap)

    overflow = centers[-1] + ordered[-1][2] - axis_max
    if overflow > 0:
        centers[-1] -= overflow
        for i in range(len(ordered) - 2, -1, -1):
            _, _, half = ordered[i]
            _, _, next_half = ordered[i + 1]
            centers[i] = min(centers[i], centers[i + 1] - half - next_half - gap)

    underflow = axis_min - (centers[0] - ordered[0][2])
    if underflow > 0:
        centers = [center + underflow for center in centers]

    return {idx: center for (idx, _, _), center in zip(ordered, centers)}


def _legalize_edge_connectors(
    result: dict[str, tuple[float, float, float]],
    pi: PlacerInput,
    cfg: BoardConfig,
) -> None:
    """Keep same-edge connectors from overlapping after edge snapping.

    Analytical placement is allowed to slide edge connectors for HPWL, but the
    subsequent board-level legalization treats edge connectors as fixed. This
    pass resolves collisions along each edge first, generically from constraints.
    """
    ref_to_idx: dict[str, int] = {}
    for i, full_ref in enumerate(pi.comp_refs):
        ref_to_idx[full_ref] = i
        ref_to_idx.setdefault(pi.kicad_refs[i], i)
    by_side: dict[str, list[tuple[int, str]]] = {}
    for ec in pi.edge_constraints:
        kref = ec.get("ref", "")
        if kref in ref_to_idx:
            by_side.setdefault(ec.get("side", "top"), []).append((ref_to_idx[kref], kref))

    def axis_limits(side: str) -> tuple[float, float]:
        axis_min = cfg.edge_margin
        axis_max = cfg.width - cfg.edge_margin
        if side == "top":
            for mc in getattr(pi, "module_constraints", []):
                headers = mc.get("headers", [])
                spacing = float(mc.get("spacing", 25.0))
                edge = mc.get("edge", "")
                if not headers or not edge:
                    continue
                header_w = max(
                    (pi.comp_widths[pi.comp_refs.index(h)] for h in headers if h in pi.comp_refs),
                    default=6.0,
                )
                if edge == "left":
                    axis_min = max(axis_min, header_w + spacing + cfg.edge_margin + 2.0)
                elif edge == "right":
                    axis_max = min(axis_max, cfg.width - header_w - spacing - cfg.edge_margin - 2.0)
        elif side == "bottom":
            # Keep bottom-edge connectors out of the bottom-right cartouche
            # reserved by the board artwork pipeline.
            axis_max = min(axis_max, cfg.width * 0.6 - 1.0)
        return axis_min, axis_max

    gap = max(0.2, getattr(cfg, "min_component_clearance", 0.5))
    for side, refs in by_side.items():
        if len(refs) < 2:
            continue
        if side in ("top", "bottom"):
            items = []
            for idx, _ in refs:
                comp_ref = pi.comp_refs[idx]
                x, _, _ = result[comp_ref]
                items.append((idx, x, pi.comp_widths[idx] / 2.0))
            axis_min, axis_max = axis_limits(side)
            packed = _pack_intervals_1d(
                items,
                axis_min=axis_min,
                axis_max=axis_max,
                gap=gap,
            )
            for idx, x in packed.items():
                comp_ref = pi.comp_refs[idx]
                _, y, rot = result[comp_ref]
                result[comp_ref] = (x, y, rot)
        elif side in ("left", "right"):
            items = []
            for idx, _ in refs:
                comp_ref = pi.comp_refs[idx]
                _, y, _ = result[comp_ref]
                items.append((idx, y, pi.comp_heights[idx] / 2.0))
            packed = _pack_intervals_1d(
                items,
                axis_min=cfg.edge_margin,
                axis_max=cfg.height - cfg.edge_margin,
                gap=gap,
            )
            for idx, y in packed.items():
                comp_ref = pi.comp_refs[idx]
                x, _, rot = result[comp_ref]
                result[comp_ref] = (x, y, rot)


def build_netlist_from_toml(pi: PlacerInput) -> Netlist:
    """Build a Netlist object from PlacerInput (DesignGraph-derived data).

    Creates NetInfo objects with pads at component centers (0,0 offset).
    The placer optimizes component-level wirelength which is correct for HPWL.
    """
    import tomllib
    from dataclasses import dataclass, field as dc_field
    from collections import defaultdict

    # Import NetInfo from the netlist module
    from placer.netlist import NetInfo

    default_design = str(SCRIPTS.parent.parent / "hardware" / "design" / "kehvm.toml")
    design_path = str(Path(os.environ.get("DESIGN_TOML", default_design)))

    with open(design_path, "rb") as f:
        board_toml = tomllib.load(f)

    ref_to_idx = {r: i for i, r in enumerate(pi.comp_refs)}

    # Collect all nets: net_name → list of component refs
    net_refs: dict[str, list[str]] = defaultdict(list)

    for alias, rel_path in board_toml.get("imports", {}).items():
        sub_path = Path(design_path).parent / rel_path
        if not sub_path.exists():
            continue
        with open(sub_path, "rb") as f:
            sub = tomllib.load(f)

        ports = sub.get("ports", {})
        for net_def in sub.get("net", []):
            net_name = net_def["name"]
            port = net_def.get("port")
            resolved_name = ports.get(port, port) if port else f"/{alias}/{net_name}"

            for pin_ref in net_def.get("pins", []):
                full_ref = f"{alias}.{pin_ref}"
                comp_ref = full_ref.rsplit(".", 1)[0]
                if comp_ref in ref_to_idx:
                    net_refs[resolved_name].append(comp_ref)

    for net_def in board_toml.get("net", []):
        net_name = net_def["name"]
        for pin_ref in net_def.get("pins", []):
            comp_ref = pin_ref.rsplit(".", 1)[0]
            if comp_ref in ref_to_idx:
                net_refs[net_name].append(comp_ref)

    # Build Netlist with proper NetInfo objects
    netlist = Netlist.__new__(Netlist)
    netlist.nets = {}
    netlist.ref_nets = defaultdict(set)
    netlist.ref_positions = {}

    for net_name, refs in net_refs.items():
        unique_refs = list(dict.fromkeys(refs))  # deduplicate preserving order
        if len(unique_refs) < 2:
            continue
        info = NetInfo(
            name=net_name,
            pads=[(ref, 0.0, 0.0) for ref in unique_refs],
        )
        netlist.nets[net_name] = info
        for ref in unique_refs:
            netlist.ref_nets[ref].add(net_name)

    return netlist


def _component_span(pi: PlacerInput, idx: int) -> float:
    """Conservative center-to-edge span for proximity constraints."""
    return max(pi.comp_widths[idx], pi.comp_heights[idx]) / 2.0


def _add_near_pair(
    pair_limits: dict[tuple[int, int], float],
    a: int,
    b: int,
    max_distance: float,
) -> None:
    if a == b:
        return
    key = (a, b) if a < b else (b, a)
    pair_limits[key] = min(pair_limits.get(key, max_distance), max_distance)


def _group_near_pairs(
    pi: PlacerInput,
    ref_to_idx: dict[str, int],
) -> dict[tuple[int, int], float]:
    """Translate declared component groups into analytical proximity pairs.

    The older constraint file has rich ``[[groups]]`` metadata, but the fast
    analytical placer only understands pairwise near constraints. This bridges
    that gap without hard-coding any refs or nets: group members are kept near
    their first listed member and near their adjacent listed neighbors.
    """
    pair_limits: dict[tuple[int, int], float] = {}
    for group in pi.group_constraints:
        refs = [ref for ref in group.get("refs", []) if ref in ref_to_idx]
        if len(refs) < 2:
            continue
        spacing = float(group.get("spacing", 2.0))
        indices = [ref_to_idx[ref] for ref in refs]

        def limit(a: int, b: int) -> float:
            body_allowance = _component_span(pi, a) + _component_span(pi, b)
            return max(3.0, min(25.0, body_allowance + spacing + 2.0))

        anchor = indices[0]
        for idx in indices[1:]:
            _add_near_pair(pair_limits, anchor, idx, limit(anchor, idx))
        for a, b in zip(indices, indices[1:]):
            _add_near_pair(pair_limits, a, b, limit(a, b))
    return pair_limits


def place(pi: PlacerInput, cfg: BoardConfig, device: str = "auto", net_weights: dict[str, float] | None = None, exclusion_zones_mm: list[tuple[float, float, float, float]] | None = None, prev_positions: dict[str, tuple[float, float]] | None = None, seed: int = 42) -> dict[str, tuple[float, float]]:
    """Run analytical placement on DesignGraph data. Returns {ref: (x, y)}."""
    device = os.environ.get("KVM_PLACER_DEVICE", device)

    # Build netlist from TOML
    netlist = build_netlist_from_toml(pi)
    print(f"  Nets: {len(netlist.nets)} ({sum(len(v.pads) for v in netlist.nets.values())} pin connections)")

    # Edge connectors are NOT fixed — they slide along their edge.
    # Only module headers with explicit positions would be fixed.
    fixed_mask = [False] * len(pi.comp_refs)

    # Near constraints
    pair_limits: dict[tuple[int, int], float] = {}
    ref_to_idx: dict[str, int] = {}
    for i, full_ref in enumerate(pi.comp_refs):
        ref_to_idx[full_ref] = i
        ref_to_idx.setdefault(pi.kicad_refs[i], i)
    for nc in pi.near_constraints:
        ref = nc.get("ref", "")
        target = nc.get("target", "")
        if ref in ref_to_idx and target in ref_to_idx:
            _add_near_pair(
                pair_limits,
                ref_to_idx[ref],
                ref_to_idx[target],
                float(nc.get("max_distance", 10.0)),
            )

    group_pairs = _group_near_pairs(pi, ref_to_idx)
    for pair, max_distance in group_pairs.items():
        pair_limits[pair] = min(pair_limits.get(pair, max_distance), max_distance)
    if group_pairs:
        print(f"  Group proximity: {len(group_pairs)} pairs from {len(pi.group_constraints)} groups")

    near_pairs = list(pair_limits.keys())
    near_max_dists = [pair_limits[pair] for pair in near_pairs]

    # Compute initial positions for edge-constrained components
    initial_positions: dict[int, tuple[float, float]] = {}
    bw, bh = cfg.width, cfg.height

    for fc in pi.fixed_constraints:
        ref = fc.get("ref", "")
        if ref not in ref_to_idx:
            continue
        idx = ref_to_idx[ref]
        initial_positions[idx] = (float(fc["x"]), float(fc["y"]))
        fixed_mask[idx] = True

    # Edge connectors: place along specified board edge
    top_connectors = []
    bottom_connectors = []
    for ec in pi.edge_constraints:
        kref = ec.get("ref", "")
        if kref not in ref_to_idx:
            continue
        idx = ref_to_idx[kref]
        side = ec.get("side", "top")
        w = pi.comp_widths[idx]
        h = pi.comp_heights[idx]
        if side == "top":
            top_connectors.append((idx, kref, w, h))
        elif side == "bottom":
            bottom_connectors.append((idx, kref, w, h))
        elif side == "left":
            initial_positions[idx] = (w / 2 + cfg.edge_margin, bh / 2)
        elif side == "right":
            initial_positions[idx] = (bw - w / 2 - cfg.edge_margin, bh / 2)

    # Distribute top-edge connectors evenly, BETWEEN module header zones.
    # Module headers on left/right edges occupy X ranges that top-edge
    # connectors must avoid (modules plug in and create a physical roof).
    if top_connectors:
        # Compute reserved X zones from module constraints.
        reserved_x = []  # [(x_min, x_max), ...]
        for mc in pi.module_constraints:
            headers = mc.get("headers", [])
            spacing = mc.get("spacing", 25.0)
            edge = mc.get("edge", "")
            if not headers or not edge:
                continue
            # Estimate module header zone from edge constraint
            hw = max((pi.comp_widths[pi.comp_refs.index(h)] for h in headers if h in pi.comp_refs), default=6.0)
            if edge == "left":
                reserved_x.append((0, hw + spacing + cfg.edge_margin + 2.0))
            elif edge == "right":
                reserved_x.append((bw - hw - spacing - cfg.edge_margin - 2.0, bw))

        # Available X range: exclude reserved zones + edge margins
        avail_min = cfg.edge_margin
        avail_max = bw - cfg.edge_margin
        for (rx_min, rx_max) in reserved_x:
            if rx_min <= avail_min + 1:
                avail_min = max(avail_min, rx_max)
            if rx_max >= avail_max - 1:
                avail_max = min(avail_max, rx_min)

        total_w = sum(w for _, _, w, _ in top_connectors)
        available = avail_max - avail_min
        gap = max(1.0, (available - total_w) / max(len(top_connectors) + 1, 1))
        x_cursor = avail_min + gap
        for idx, kref, w, h in top_connectors:
            initial_positions[idx] = (x_cursor + w / 2, h / 2 + cfg.edge_margin)
            x_cursor += w + gap
        print(f"  Top-edge connectors: X range [{avail_min:.0f}, {avail_max:.0f}]mm "
              f"({len(top_connectors)} connectors, {len(reserved_x)} module zones excluded)")

    # Distribute bottom-edge connectors evenly, avoiding the cartouche zone.
    # The cartouche occupies the right 40% + 1mm of the bottom edge.
    if bottom_connectors:
        cart_start_x = bw * 0.6 - 1.0  # cartouche starts here
        usable_w = cart_start_x  # only use the left portion
        total_w = sum(w for _, _, w, _ in bottom_connectors)
        gap = max(1.0, (usable_w - total_w) / (len(bottom_connectors) + 1))
        x_cursor = gap
        for idx, kref, w, h in bottom_connectors:
            initial_positions[idx] = (x_cursor + w / 2, bh - h / 2 - cfg.edge_margin)
            x_cursor += w + gap

    # Module headers: no forced initial position — let the placer optimize.
    # The post-placement constraint (below) will pair them with correct spacing.

    if initial_positions:
        print(f"  Fixed positions: {len(initial_positions)} components")

    # Warm-start from previous round's positions (if available).
    # Edge/fixed positions already set above take priority.
    if prev_positions:
        for ref, (px, py) in prev_positions.items():
            idx = None
            for i, cr in enumerate(pi.comp_refs):
                if cr == ref:
                    idx = i
                    break
            if idx is not None and idx not in initial_positions:
                initial_positions[idx] = (px, py)
        print(f"  Warm-start: {len(prev_positions)} positions from previous round")

    # Extract module pairs for the placer objective.
    module_pairs = []
    for mc in pi.module_constraints:
        headers = mc.get("headers", [])
        spacing = mc.get("spacing", 25.0)
        refs_in_placer = [(h, pi.comp_refs.index(h)) for h in headers if h in pi.comp_refs]
        if len(refs_in_placer) >= 2:
            idx_a = refs_in_placer[0][1]
            idx_b = refs_in_placer[1][1]
            module_pairs.append((idx_a, idx_b, spacing))
    if module_pairs:
        print(f"  Module pairs: {len(module_pairs)} pairs for analytical placement")

    # Use fast placer (analytical gradients, no autograd)
    from placer.fast_placer import place_fast
    positions_mm = place_fast(
        board_w_mm=cfg.width,
        board_h_mm=cfg.height,
        comp_refs=pi.comp_refs,
        comp_widths_mm=pi.comp_widths,
        comp_heights_mm=pi.comp_heights,
        fixed_mask=fixed_mask,
        netlist=netlist,
        near_pairs=near_pairs,
        near_max_dists=near_max_dists,
        bga_indices=pi.bga_indices,
        bga_radii_mm=pi.bga_radii,
        max_iterations=cfg.analytical_max_iterations,
        device=device,
        lr_scale=cfg.analytical_lr_scale,
        target_density=cfg.analytical_target_density,
        density_bin_size_mm=cfg.analytical_density_bin_size,
        w_dn=cfg.analytical_density_weight,
        w_nr=cfg.analytical_near_weight,
        momentum=cfg.analytical_nesterov_momentum,
        initial_positions=initial_positions,
        net_weights=net_weights,
        exclusion_zones_mm=exclusion_zones_mm,
        module_pairs=module_pairs if module_pairs else None,
        seed=seed,
    )

    # Collect results: {ref: (x, y, rotation)}
    result: dict[str, tuple[float, float, float]] = {}
    for i, ref in enumerate(pi.comp_refs):
        x = float(positions_mm[i, 0])
        y = float(positions_mm[i, 1])
        result[ref] = (x, y, 0.0)

    # Apply edge constraints: snap components to their designated edge,
    # rotate to face outward (connector opening toward board edge)
    for ec in pi.edge_constraints:
        kref = ec.get("ref", "")
        if kref not in ref_to_idx:
            continue
        idx = ref_to_idx[kref]
        comp_ref = pi.comp_refs[idx]
        w = pi.comp_widths[idx]
        h = pi.comp_heights[idx]
        side = ec.get("side", "top")
        rot = float(ec.get("rotation", 0))
        x, y, _ = result[comp_ref]

        if side == "top":
            y = h / 2 + cfg.edge_margin
        elif side == "bottom":
            y = bh - h / 2 - cfg.edge_margin
        elif side == "left":
            x = w / 2 + cfg.edge_margin
        elif side == "right":
            x = bw - w / 2 - cfg.edge_margin

        # Clamp so the component stays fully on-board.
        # Account for origin offset (pin headers have origin at pin 1, not center).
        co_x, co_y = pi.comp_origin_offsets[idx] if idx < len(pi.comp_origin_offsets) else (0, 0)
        x_min = w / 2 + cfg.edge_margin - co_x
        x_max = bw - w / 2 - cfg.edge_margin - co_x
        y_min = h / 2 + cfg.edge_margin - co_y
        y_max = bh - h / 2 - cfg.edge_margin - co_y
        x = max(x_min, min(x, x_max))
        y = max(y_min, min(y, y_max))
        result[comp_ref] = (x, y, rot)

    _legalize_edge_connectors(result, pi, cfg)

    # Apply module constraints: pair headers side by side.
    # spacing = distance between the two header rows (module width).
    # Both headers share the same Y, separated in X by spacing.
    # If edge is specified, lock the pair to that board edge.
    for mc in pi.module_constraints:
        headers = mc.get("headers", [])
        spacing = mc.get("spacing", 25.0)
        mod_edge = mc.get("edge", "")
        if len(headers) < 2:
            continue
        valid = [(href, ref_to_idx[href]) for href in headers if href in ref_to_idx]
        if not valid:
            continue

        max_h = max(pi.comp_heights[idx] for _, idx in valid)
        max_w = max(pi.comp_widths[idx] for _, idx in valid)

        # Use the placer's optimized Y position (vertical placement along the edge)
        avg_y = sum(result[pi.comp_refs[idx]][1] for _, idx in valid) / len(valid)
        avg_y = max(max_h / 2 + cfg.edge_margin, min(avg_y, bh - max_h / 2 - cfg.edge_margin))

        # Determine X position based on edge constraint
        if mod_edge == "left":
            # First header flush to left edge, second header at +spacing
            base_x = max_w / 2 + cfg.edge_margin
        elif mod_edge == "right":
            # Second header flush to right edge, first at -spacing
            base_x = bw - max_w / 2 - cfg.edge_margin - spacing * (len(valid) - 1)
        else:
            # No edge: use placer's average X
            base_x = sum(result[pi.comp_refs[idx]][0] for _, idx in valid) / len(valid)
            base_x -= spacing * (len(valid) - 1) / 2.0

        for i_h, (href, idx) in enumerate(valid):
            w = pi.comp_widths[idx]
            h_comp = pi.comp_heights[idx]
            co_x, co_y = pi.comp_origin_offsets[idx] if idx < len(pi.comp_origin_offsets) else (0, 0)
            x = base_x + i_h * spacing
            x = max(w / 2 + cfg.edge_margin - co_x, min(x, bw - w / 2 - cfg.edge_margin - co_x))
            y_clamped = max(h_comp / 2 + cfg.edge_margin - co_y, min(avg_y, bh - h_comp / 2 - cfg.edge_margin - co_y))
            result[pi.comp_refs[idx]] = (x, y_clamped, 0.0)

    for fc in pi.fixed_constraints:
        ref = fc.get("ref", "")
        if ref not in ref_to_idx:
            continue
        idx = ref_to_idx[ref]
        comp_ref = pi.comp_refs[idx]
        result[comp_ref] = (
            float(fc["x"]),
            float(fc["y"]),
            float(fc.get("rotation", 0.0) or 0.0),
        )

    return result


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Place components from DesignGraph TOML")
    parser.add_argument("design", nargs="?",
                        default=str(SCRIPTS.parent.parent / "hardware" / "design" / "kehvm.toml"),
                        help="Path to design TOML")
    parser.add_argument("-o", "--output", default="/tmp/placed-from-dg.kicad_pcb")
    cli = parser.parse_args()

    t0 = time.time()
    design_path = Path(cli.design)
    constraints_path = design_path.parent.parent / "constraints.toml"
    cfg = BoardConfig.from_toml(design_path, constraints_path)

    pi = PlacerInput.from_toml(
        str(design_path),
        str(constraints_path) if constraints_path.exists() else None,
    )
    print(f"Loaded {len(pi.comp_refs)} components, {len(pi.bga_indices)} BGAs")

    positions = place(pi, cfg)
    dt = time.time() - t0
    print(f"\nPlaced {len(positions)} components in {dt:.1f}s")

    from designgraph import DesignGraph
    d = DesignGraph.from_toml(str(design_path))
    for ref, (x, y) in positions.items():
        d.set_position(ref, x, y, 0.0)
    d.to_kicad_pcb(cli.output)
    print(f"Exported to {cli.output}")

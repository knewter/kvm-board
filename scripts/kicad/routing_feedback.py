"""routing_feedback.py — Parse router output and DRC results into a feedback JSON.

The feedback dict is consumed by the next placement round to re-weight congested
nets and mark conflict zones.

Output schema:
  {
    "failed_net_weights": {net_name: weight, ...},
    "congestion_bins":    [[x_bin, y_bin, severity], ...],
    "zone_conflicts":     [[x_mm, y_mm, radius_mm], ...],
  }
"""

from __future__ import annotations

import json
import math
from pathlib import Path


def extract_feedback(
    router_summaries: list[dict],
    drc_shorts: list[dict],
    previous_net_weights: dict[str, float],
    density_bin_size_mm: float,
    board_w_mm: float,
    board_h_mm: float,
    net_weight_multiplier: float = 3.0,
    net_weight_cap: float = 5.0,
    zone_conflict_radius_mm: float = 4.0,
    drc_unconnected: list[dict] = None,
) -> dict:
    """Produce a feedback dict from routing results.

    Parameters
    ----------
    router_summaries:
        List of per-step routing result dicts.  Each may contain:
          - "failed_single": list of net name strings
          - "failed_multipoint": list of {"net_name": str, "failed_pads": [{"component_ref", "pad_number", "x", "y"}]}
    drc_shorts:
        List of DRC short-violation dicts, each with:
          - "description": str (human-readable)
          - "items": list of {"pos": {"x": float, "y": float}}
    previous_net_weights:
        Net weights from the previous round (empty dict on round 1).
    density_bin_size_mm:
        Grid cell size in mm for congestion binning.
    board_w_mm, board_h_mm:
        Board dimensions (not used for clipping yet, kept for future use).
    net_weight_multiplier:
        Multiplier applied to each previously-failed net's weight.
    net_weight_cap:
        Maximum allowed net weight.
    zone_conflict_radius_mm:
        Radius (mm) assigned to each deduplicated DRC short position.

    Returns
    -------
    dict with keys "failed_net_weights", "congestion_bins", "zone_conflicts".
    """
    # --- collect all failed nets and their pad positions ---
    failed_nets: set[str] = set()
    # net_name -> list of (x, y) for pads that failed
    failed_pad_positions: dict[str, list[tuple[float, float]]] = {}

    for summary in router_summaries:
        for net_name in summary.get("failed_single", []):
            failed_nets.add(net_name)

        for mp in summary.get("failed_multipoint", []):
            net_name = mp.get("net_name", "")
            if not net_name:
                continue
            failed_nets.add(net_name)
            pads = mp.get("failed_pads", [])
            for pad in pads:
                x = pad.get("x")
                y = pad.get("y")
                if x is not None and y is not None:
                    failed_pad_positions.setdefault(net_name, []).append((float(x), float(y)))

    # --- extract failed nets from DRC unconnected items and shorts ---
    import re
    POWER_NETS = frozenset({'GND', '+3V3', '+1V2', '+1V8', '+2V5', '+5V', 'HDMI_5V'})

    # From unconnected items: parse net name from item description "[NetName]"
    for item in (drc_unconnected or []):
        for sub in item.get("items", []):
            desc = sub.get("description", "")
            m = re.search(r'\[([^\]]+)\]', desc)
            if m:
                net = m.group(1)
                if net not in POWER_NETS:
                    failed_nets.add(net)
                pos = sub.get("pos", {})
                x, y = pos.get("x"), pos.get("y")
                if x is not None and y is not None:
                    failed_pad_positions.setdefault(net, []).append((float(x), float(y)))

    # From shorts: parse net names from description "nets X and Y"
    for short in drc_shorts:
        desc = short.get("description", "")
        m = re.search(r'nets\s+(.*?)\s+and\s+(.*?)\)', desc)
        if m:
            for net in (m.group(1), m.group(2)):
                if net not in POWER_NETS:
                    failed_nets.add(net)

    # --- build failed_net_weights ---
    failed_net_weights: dict[str, float] = {}
    for net_name in failed_nets:
        prev = previous_net_weights.get(net_name, 1.0)
        new_weight = min(prev * net_weight_multiplier, net_weight_cap)
        failed_net_weights[net_name] = new_weight

    # --- build congestion_bins ---
    # Map each failed pad position to a density grid bin.
    # Severity = number of failures at each bin position (weighted by count).
    # A bin with 5 failures pushes harder than a bin with 1.
    bin_counts: dict[tuple[int, int], int] = {}
    for positions in failed_pad_positions.values():
        for x, y in positions:
            bin_x = int(x / density_bin_size_mm)
            bin_y = int(y / density_bin_size_mm)
            key = (bin_x, bin_y)
            bin_counts[key] = bin_counts.get(key, 0) + 1

    # Normalize severity: 1 failure = 2.0, max failures = 5.0
    # Higher severity = stronger density repulsion at congested bins
    max_count = max(bin_counts.values()) if bin_counts else 1
    congestion_bins: list[list] = []
    for (bin_x, bin_y), count in bin_counts.items():
        severity = 2.0 + 3.0 * (count / max_count)
        congestion_bins.append([bin_x, bin_y, round(severity, 2)])

    # --- build zone_conflicts from DRC shorts ---
    # Deduplicate by rounding to nearest mm.
    seen_rounded: set[tuple[int, int]] = set()
    zone_conflicts: list[list] = []
    for violation in drc_shorts:
        for item in violation.get("items", []):
            pos = item.get("pos", {})
            x = pos.get("x")
            y = pos.get("y")
            if x is None or y is None:
                continue
            x_f = float(x)
            y_f = float(y)
            rounded_key = (round(x_f), round(y_f))
            if rounded_key not in seen_rounded:
                seen_rounded.add(rounded_key)
                zone_conflicts.append([x_f, y_f, zone_conflict_radius_mm])

    return {
        "failed_net_weights": failed_net_weights,
        "congestion_bins": congestion_bins,
        "zone_conflicts": zone_conflicts,
    }


def save_feedback(feedback: dict, path: str | Path) -> None:
    """Write a feedback dict to a JSON file."""
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(feedback, fh, indent=2)


def load_feedback(path: str | Path) -> dict:
    """Load a feedback dict from a JSON file."""
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)

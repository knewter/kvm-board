"""Shared routing manifest — tracks which nets are routed across pipeline steps.

Each pipeline step reads the manifest to skip completed nets and writes
updates after routing. This prevents step N from re-routing step M's nets.

Manifest format (JSON):
{
    "nets": {
        "ETH_TXP": {
            "status": "complete",
            "step": "diff_pairs",
            "pads_connected": [[177.43, 89.92], [187.43, 57.90]],
            "pads_total": 2
        },
        ...
    }
}
"""
from __future__ import annotations

import json
import os
from typing import Dict, List, Optional, Set, Tuple


MANIFEST_FILENAME = "routing_manifest.json"


def _default_manifest_path(pcb_path: str) -> str:
    """Derive manifest path from PCB file path (same directory)."""
    return os.path.join(os.path.dirname(os.path.abspath(pcb_path)), MANIFEST_FILENAME)


def load_manifest(pcb_path: str, manifest_path: Optional[str] = None) -> dict:
    """Load routing manifest. Returns empty manifest if file doesn't exist."""
    path = manifest_path or _default_manifest_path(pcb_path)
    if os.path.exists(path):
        with open(path) as f:
            return json.load(f)
    return {"nets": {}}


def save_manifest(manifest: dict, pcb_path: str, manifest_path: Optional[str] = None) -> str:
    """Save routing manifest. Returns the path written to."""
    path = manifest_path or _default_manifest_path(pcb_path)
    with open(path, "w") as f:
        json.dump(manifest, f, indent=2)
    return path


def get_completed_net_names(manifest: dict) -> Set[str]:
    """Return set of net names marked as complete in the manifest."""
    return {name for name, info in manifest.get("nets", {}).items()
            if info.get("status") == "complete"}


def mark_nets_complete(
    manifest: dict,
    net_names: List[str],
    step_name: str,
    pcb_data=None,
) -> dict:
    """Mark nets as complete in the manifest.

    If pcb_data is provided, records which pads are connected for each net.
    """
    for name in net_names:
        entry = {
            "status": "complete",
            "step": step_name,
        }
        if pcb_data:
            # Find pads for this net
            for net_id, net in pcb_data.nets.items():
                if net.name == name:
                    pads = pcb_data.pads_by_net.get(net_id, [])
                    entry["pads_connected"] = [
                        [round(p.global_x, 3), round(p.global_y, 3)]
                        for p in pads
                    ]
                    entry["pads_total"] = len(pads)
                    break
        manifest.setdefault("nets", {})[name] = entry
    return manifest


def filter_unrouted_nets(
    net_names: List[str],
    manifest: dict,
) -> Tuple[List[str], int]:
    """Filter out nets that are already complete in the manifest.

    Returns (filtered_net_names, num_skipped).
    """
    completed = get_completed_net_names(manifest)
    filtered = [n for n in net_names if n not in completed]
    skipped = len(net_names) - len(filtered)
    return filtered, skipped

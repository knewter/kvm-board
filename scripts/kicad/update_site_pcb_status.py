#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Refresh static PCB status JSON consumed by the Astro site."""

from __future__ import annotations

import json
import sys
from pathlib import Path


def count_drc(drc: dict) -> tuple[int, int, int]:
    violations = drc.get("violations", [])
    shorts = sum(1 for v in violations if v.get("type") == "shorting_items")
    unconnected = len(drc.get("unconnected_items", []))
    return shorts, unconnected, len(violations)


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: update_site_pcb_status.py <site-public-pcb-dir>", file=sys.stderr)
        return 2

    site_dir = Path(sys.argv[1])
    drc_path = site_dir / "drc-results.json"
    if not drc_path.exists():
        print(f"DRC JSON not found: {drc_path}", file=sys.stderr)
        return 1

    drc = json.loads(drc_path.read_text())
    shorts, unconnected, violations = count_drc(drc)

    (site_dir / "router-failures.json").write_text(
        json.dumps(
            {
                "counts_by_kind": {},
                "failed_nets": [],
                "failure_record_count": 0,
                "fragment_nets": 0,
                "records": [],
            },
            indent=2,
        )
        + "\n"
    )

    clean = shorts == 0 and unconnected == 0 and violations == 0

    (site_dir / "pipeline-progress.json").write_text(
        json.dumps(
            {
                "best_round": 0,
                "best_score": float(shorts + unconnected + violations),
                "drc": {
                    "shorts": shorts,
                    "unconnected": unconnected,
                    "violations": violations,
                },
                "status": "done" if clean else "needs_attention",
                "steps": [
                    {
                        "details": {"source": "hardware/kvm-carrier.kicad_pcb"},
                        "name": "Promoted routed PCB",
                        "status": "done",
                        "tool": "router",
                    },
                    {
                        "details": {
                            "shorts": shorts,
                            "unconnected": unconnected,
                            "violations": violations,
                        },
                        "name": "KiCad DRC",
                        "status": "done" if clean else "needs_attention",
                        "tool": "drc",
                    },
                    {
                        "details": {
                            "glb": "kvm-board.glb",
                            "renders": [
                                "pcb-3d-top.png",
                                "pcb-3d-bottom.png",
                                "pipeline-render.png",
                                "pcb-all-layers.svg",
                            ],
                        },
                        "name": "Site assets",
                        "status": "done",
                        "tool": "render",
                    },
                ],
            },
            indent=2,
        )
        + "\n"
    )

    print(
        f"Updated site status: {shorts} shorts, {unconnected} unconnected, "
        f"{violations} total DRC violations"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

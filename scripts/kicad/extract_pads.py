#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Extract pad positions from a finalized .kicad_pcb and write JSON.

Usage:
    python extract_pads.py <pcb_path> <output_json>

The output JSON is consumed by the Rust router via --pad-positions,
or parsed directly by the pipeline orchestrator.
"""
import json
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from fast_loop import extract_pad_positions


def main():
    if len(sys.argv) < 3:
        print("Usage: extract_pads.py <pcb_path> <output_json>", file=sys.stderr)
        sys.exit(1)

    pcb_path = sys.argv[1]
    output_json = sys.argv[2]

    pad_pos = extract_pad_positions(pcb_path)

    with open(output_json, "w") as f:
        json.dump(pad_pos, f)

    # Summary to stderr
    routable = sum(1 for k in pad_pos if not k.startswith("__"))
    obstacle = sum(1 for k in pad_pos if k.startswith("__") and k != "__sibling_nets__")
    print(f"  extracted {routable} routable nets, {obstacle} obstacle entries -> {output_json}", file=sys.stderr)


if __name__ == "__main__":
    main()

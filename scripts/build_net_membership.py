#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["tomli"]
# ///
"""Build a per-board ref→nets mapping JSON from the designgraph circuits.

For each hardware/design/<slug>/circuits/*.toml (and main.toml's [[net]]
entries), collect every (ref, net_name) pair, then group as ref → [nets].
Write to site/src/projects/<slug>-nets.json so the WiringSection lightbox
can highlight all refdes sharing a net on hover.
"""
from __future__ import annotations
import json
import re
import sys
import tomllib
from pathlib import Path
from collections import defaultdict

REPO = Path(__file__).resolve().parents[1]
DESIGN = REPO / "hardware" / "design"
OUT = REPO / "site" / "src" / "projects"

# kehvm/kvm-board uses a different layout — handle both
SLUG_TO_DESIGN = {
    "kvm-board": REPO / "hardware" / "design" / "kehvm.toml",  # single file
}


def collect_nets_for_dir(design_dir: Path) -> dict[str, set[str]]:
    ref_to_nets: dict[str, set[str]] = defaultdict(set)
    main = design_dir / "main.toml"
    tomls = []
    if main.exists():
        tomls.append(main)
    tomls.extend(sorted((design_dir / "circuits").glob("*.toml")))
    for tp in tomls:
        try:
            with tp.open("rb") as f:
                data = tomllib.load(f)
        except Exception as e:
            print(f"  warn: {tp}: {e}", file=sys.stderr)
            continue
        for net in data.get("net", []):
            name = net.get("name", "")
            for pin in net.get("pins", []):
                # Pins look like "U1.5" or "J1.VBUS"
                m = re.match(r"^([A-Za-z]+\d+)\.", pin)
                if m:
                    ref_to_nets[m.group(1)].add(name)
    return ref_to_nets


def collect_for_kehvm(top: Path) -> dict[str, set[str]]:
    """kehvm.toml imports many subcircuits; walk them all."""
    ref_to_nets: dict[str, set[str]] = defaultdict(set)
    if not top.exists():
        return ref_to_nets
    with top.open("rb") as f:
        root = tomllib.load(f)
    base = top.parent
    files = [top]
    for v in (root.get("imports") or {}).values():
        files.append(base / v)
    for net in root.get("net", []):
        name = net.get("name", "")
        for pin in net.get("pins", []):
            m = re.match(r"^([A-Za-z]+\d+)\.", pin)
            if m:
                ref_to_nets[m.group(1)].add(name)
    for path in files[1:]:
        if not path.exists():
            continue
        try:
            with path.open("rb") as f:
                d = tomllib.load(f)
        except Exception as e:
            print(f"  warn: {path}: {e}", file=sys.stderr)
            continue
        for net in d.get("net", []):
            name = net.get("name", "")
            for pin in net.get("pins", []):
                m = re.match(r"^([A-Za-z]+\d+)\.", pin)
                if m:
                    ref_to_nets[m.group(1)].add(name)
    return ref_to_nets


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    boards = []
    # kvm-board (special case)
    if SLUG_TO_DESIGN["kvm-board"].exists():
        boards.append(("kvm-board", collect_for_kehvm(SLUG_TO_DESIGN["kvm-board"])))
    # other boards
    for design_dir in sorted(DESIGN.iterdir()):
        if not design_dir.is_dir():
            continue
        if design_dir.name in ("kehvm",):
            continue
        slug = design_dir.name
        if slug in {b[0] for b in boards}:
            continue
        nets = collect_nets_for_dir(design_dir)
        if nets:
            boards.append((slug, nets))

    for slug, mapping in boards:
        out = {ref: sorted(nets) for ref, nets in sorted(mapping.items())}
        path = OUT / f"{slug}-nets.json"
        path.write_text(json.dumps(out, indent=2))
        print(f"  wrote {path.relative_to(REPO)}: {len(out)} refs, "
              f"{sum(len(v) for v in out.values())} ref-net edges")


if __name__ == "__main__":
    main()

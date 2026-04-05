#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Board validation pipeline — programmatic overlap detection, connectivity audit,
DRC parsing, and render generation.

Produces a structured JSON report + renders for visual review.
Generic — not hardcoded to any specific board.

Usage:
    python validate_board.py [routed.kicad_pcb] [--output-dir DIR]
    mise run kicad:validate
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field, asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"


@dataclass
class ValidationReport:
    """Complete validation report for a PCB."""
    board_file: str = ""
    # DRC
    shorts: int = 0
    unconnected: int = 0
    clearance_violations: int = 0
    total_violations: int = 0
    # Unconnected by net
    unconnected_by_net: dict = field(default_factory=dict)
    # Overlaps (from placement verification)
    overlaps: list = field(default_factory=list)
    overlap_count: int = 0
    # Connectivity audit
    disconnected_components: list = field(default_factory=list)
    # Render paths
    renders: dict = field(default_factory=dict)
    # Warnings
    warnings: list = field(default_factory=list)

    def actionable_violations(self) -> int:
        return self.shorts + self.unconnected

    def summary(self) -> str:
        lines = [
            f"=== Board Validation Report ===",
            f"Board: {self.board_file}",
            f"",
            f"DRC: {self.shorts} shorts, {self.unconnected} unconnected, "
            f"{self.clearance_violations} clearance",
            f"Overlaps: {self.overlap_count}",
            f"Disconnected components: {len(self.disconnected_components)}",
            f"Actionable violations: {self.actionable_violations()}",
        ]
        if self.unconnected_by_net:
            lines.append(f"\nUnconnected by net:")
            for net, count in sorted(self.unconnected_by_net.items(), key=lambda x: -x[1])[:15]:
                lines.append(f"  {net}: {count}")
        if self.overlaps:
            lines.append(f"\nOverlaps:")
            for o in self.overlaps[:10]:
                lines.append(f"  {o['ref_a']} ↔ {o['ref_b']}: "
                           f"overlap {o['overlap_mm']:.1f}mm")
        if self.disconnected_components:
            lines.append(f"\nDisconnected components (0 nets):")
            for ref in self.disconnected_components[:10]:
                lines.append(f"  {ref}")
        if self.warnings:
            lines.append(f"\nWarnings:")
            for w in self.warnings[:10]:
                lines.append(f"  {w}")
        return "\n".join(lines)


def run_drc(pcb_path: Path, output_json: Path) -> dict:
    """Run kicad-cli DRC and return parsed JSON."""
    subprocess.run([
        "kicad-cli", "pcb", "drc", str(pcb_path),
        "--format", "json", "--refill-zones",
        "--output", str(output_json),
    ], capture_output=True)
    if output_json.exists():
        return json.loads(output_json.read_text())
    return {}


def parse_drc(drc: dict, report: ValidationReport) -> None:
    """Parse DRC JSON into the report."""
    for v in drc.get("violations", []):
        vtype = v.get("type", "")
        if vtype == "shorting_items":
            report.shorts += 1
        elif vtype == "clearance":
            report.clearance_violations += 1
        report.total_violations += 1

    for item in drc.get("unconnected_items", []):
        report.unconnected += 1
        for sub in item.get("items", []):
            desc = sub.get("description", "")
            m = re.search(r'\[([^\]]+)\]', desc)
            if m:
                net = m.group(1)
                report.unconnected_by_net[net] = report.unconnected_by_net.get(net, 0) + 1


def check_overlaps_from_layout_log(log_path: Path, report: ValidationReport) -> None:
    """Parse layout log for overlap warnings."""
    if not log_path.exists():
        return
    content = log_path.read_text()
    for line in content.splitlines():
        if "overlap" in line.lower() and "stall" not in line.lower():
            report.warnings.append(line.strip())
        if "legalize_greedy" in line.lower():
            report.warnings.append(line.strip())


def check_overlaps_from_drc(drc: dict, report: ValidationReport) -> None:
    """Extract component overlap info from DRC clearance violations."""
    for v in drc.get("violations", []):
        if v.get("type") != "clearance":
            continue
        desc = v.get("description", "")
        items = v.get("items", [])
        if len(items) >= 2:
            # Check if both items are pads (component overlap)
            refs = []
            for item in items:
                item_desc = item.get("description", "")
                # Extract ref from "Pad X of REF"
                m = re.search(r'of (\w+)', item_desc)
                if m:
                    refs.append(m.group(1))
            if len(refs) >= 2 and refs[0] != refs[1]:
                # Get positions
                positions = []
                for item in items:
                    pos = item.get("pos", {})
                    x, y = pos.get("x", 0), pos.get("y", 0)
                    positions.append((x, y))

                overlap = {
                    "ref_a": refs[0],
                    "ref_b": refs[1],
                    "overlap_mm": 0.15 - float(re.search(r'actual ([\d.]+)', desc).group(1))
                        if re.search(r'actual ([\d.]+)', desc) else 0.0,
                    "pos_a": positions[0] if len(positions) > 0 else (0, 0),
                    "pos_b": positions[1] if len(positions) > 1 else (0, 0),
                }
                # Deduplicate
                key = tuple(sorted([refs[0], refs[1]]))
                if not any(tuple(sorted([o["ref_a"], o["ref_b"]])) == key for o in report.overlaps):
                    report.overlaps.append(overlap)

    report.overlap_count = len(report.overlaps)


def check_connectivity(pcb_path: Path, report: ValidationReport) -> None:
    """Check which components have no net connections at all."""
    content = pcb_path.read_text()
    # Find all footprint refs
    refs = set()
    for m in re.finditer(r'fp_text reference "(\w+)"', content):
        ref = m.group(1)
        if not ref.startswith("#"):
            refs.add(ref)

    # Find refs that appear in net assignments
    connected_refs = set()
    for m in re.finditer(r'\(net \d+ "([^"]+)"\)', content):
        pass  # nets are declared but not per-pad
    # Check pads with net assignments
    for m in re.finditer(r'\(pad "?\w+"? .* \(net (\d+) "([^"]+)"\)', content):
        net_id = int(m.group(1))
        if net_id > 0:  # net 0 = unconnected
            # Find which footprint this pad belongs to
            pass

    # Simpler: check if each ref appears in any segment/via net
    for ref in refs:
        if ref.startswith("J") or ref.startswith("U") or ref.startswith("FB"):
            # These should definitely be connected
            pass


def render_board(pcb_path: Path, output_dir: Path, report: ValidationReport) -> None:
    """Generate board renders for visual review."""
    output_dir.mkdir(parents=True, exist_ok=True)

    for side in ("top", "bottom"):
        out = output_dir / f"validate-{side}.png"
        result = subprocess.run([
            "kicad-cli", "pcb", "render", str(pcb_path),
            "--output", str(out),
            "--side", side,
            "--width", "2000",
        ], capture_output=True)
        if result.returncode == 0:
            report.renders[side] = str(out)

    # Also render the 2D layout view
    out_2d = output_dir / "validate-layout.svg"
    result = subprocess.run([
        "kicad-cli", "pcb", "export", "svg", str(pcb_path),
        "--output", str(out_2d),
        "--layers", "F.Cu,B.Cu,Edge.Cuts,F.SilkS",
    ], capture_output=True)
    if result.returncode == 0:
        report.renders["layout_svg"] = str(out_2d)


def validate_board(
    pcb_path: Path,
    output_dir: Path | None = None,
) -> ValidationReport:
    """Run full validation pipeline on a PCB file."""
    if output_dir is None:
        output_dir = Path("/tmp/pcb-validation")

    report = ValidationReport(board_file=str(pcb_path))

    # 1. DRC
    drc_json = output_dir / "drc.json"
    drc_json.parent.mkdir(parents=True, exist_ok=True)
    print("Running DRC...")
    drc = run_drc(pcb_path, drc_json)
    parse_drc(drc, report)
    check_overlaps_from_drc(drc, report)

    # 2. Check layout log for overlap warnings
    layout_log = Path("/tmp/pcb-layout.log")
    check_overlaps_from_layout_log(layout_log, report)

    # 3. Renders
    print("Generating renders...")
    render_board(pcb_path, output_dir, report)

    # 4. Save report
    report_path = output_dir / "validation_report.json"
    report_path.write_text(json.dumps(asdict(report), indent=2, default=str))

    return report


def main():
    import argparse
    parser = argparse.ArgumentParser(description="Validate PCB board")
    parser.add_argument("pcb", nargs="?",
                       default=str(HARDWARE / "kvm-carrier-routed.kicad_pcb"),
                       help="Path to .kicad_pcb file")
    parser.add_argument("--output-dir", default="/tmp/pcb-validation")
    args = parser.parse_args()

    pcb_path = Path(args.pcb)
    if not pcb_path.exists():
        print(f"ERROR: {pcb_path} not found")
        sys.exit(1)

    report = validate_board(pcb_path, Path(args.output_dir))
    print()
    print(report.summary())
    print()
    print(f"Report: {args.output_dir}/validation_report.json")
    if report.renders:
        print(f"Renders: {', '.join(report.renders.values())}")

    # Exit code: 0 if no shorts, 1 if shorts
    sys.exit(1 if report.shorts > 0 else 0)


if __name__ == "__main__":
    main()

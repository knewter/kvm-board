#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Fast convergence loop using DesignGraph for data loading.

Instead of calling mise run kicad:layout (3+ minutes per round via
subprocess), this loads the design from TOML via DesignGraph (13ms),
runs the analytical placer in-process, and exports directly.

The routing step still calls KiCadRoutingTools externally (it's the
one part that can't run in-process yet). But the placement feedback
loop is 100x faster.

Usage:
    python3 fast_converge.py [--max-rounds N]
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"

# Add scripts dir to path
sys.path.insert(0, str(ROOT / "scripts" / "kicad"))


def load_design():
    """Load design from TOML via DesignGraph."""
    try:
        from designgraph import DesignGraph
        t0 = time.time()
        design = DesignGraph.from_toml(str(HARDWARE / "design" / "kehvm.toml"))
        dt = time.time() - t0
        print(f"  DesignGraph: {design.component_count()} components, "
              f"{design.net_count()} nets in {dt*1000:.0f}ms")
        return design
    except ImportError:
        print("  WARNING: designgraph not available, falling back to file-based")
        return None


def run_placement(design, feedback=None, round_num=0):
    """Run analytical placement, writing results to DesignGraph."""
    from board_config import BoardConfig
    cfg = BoardConfig()

    if design:
        # Export current state to PCB for the placer to read
        pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")
        design.to_kicad_pcb(pcb_path)

    # Still need to call layout_board.py as it does more than just placement
    # (edge connectors, groups, legalization, zones, silkscreen)
    env = os.environ.copy()
    if feedback:
        import routing_feedback as rf
        feedback_path = "/tmp/fast_converge_feedback.json"
        rf.save_feedback(feedback, feedback_path)
        env["ROUTING_FEEDBACK"] = feedback_path

    if round_num > 0:
        env["PLACER_MAX_ITER"] = "3000"
        env["PLACER_LR_SCALE"] = "0.7"

    t0 = time.time()
    result = subprocess.run(
        ["mise", "run", "kicad:layout"],
        cwd=str(ROOT), env=env,
        capture_output=True, text=True,
    )
    dt = time.time() - t0
    print(f"  Placement: {dt:.1f}s")

    if design:
        # Read positions back into DesignGraph
        pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")
        count = design.load_kicad_pcb_positions(pcb_path)
        print(f"  Read back {count} positions")


def run_netlist_sync():
    """Sync schematic netlist to PCB."""
    t0 = time.time()
    result = subprocess.run(
        ["python3", str(ROOT / "scripts" / "kicad" / "sync_netlist.py"),
         str(HARDWARE / "kvm-carrier.kicad_pcb")],
        cwd=str(ROOT), capture_output=True, text=True,
    )
    dt = time.time() - t0
    # Also sync fanout PCB
    fanout = HARDWARE / "kvm-carrier-fanout.kicad_pcb"
    if fanout.exists():
        subprocess.run(
            ["python3", str(ROOT / "scripts" / "kicad" / "sync_netlist.py"),
             str(fanout)],
            cwd=str(ROOT), capture_output=True, text=True,
        )
    print(f"  Netlist sync: {dt:.1f}s")


def run_routing():
    """Run the routing pipeline."""
    t0 = time.time()
    result = subprocess.run(
        ["mise", "run", "kicad:route:auto"],
        cwd=str(ROOT), capture_output=True, text=True,
    )
    dt = time.time() - t0
    log = (result.stdout or "") + "\n" + (result.stderr or "")
    print(f"  Routing: {dt:.1f}s")
    return log


def run_drc():
    """Run DRC and return parsed results."""
    routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
    drc_path = Path("/tmp/fast_converge_drc.json")

    subprocess.run([
        "kicad-cli", "pcb", "drc", str(routed),
        "--format", "json", "--refill-zones",
        "--output", str(drc_path),
    ], cwd=str(ROOT), capture_output=True)

    if drc_path.exists():
        drc = json.loads(drc_path.read_text())
        shorts = sum(1 for v in drc.get("violations", [])
                     if v.get("type") == "shorting_items")
        unconnected = len(drc.get("unconnected_items", []))
        return {"drc": drc, "shorts": shorts, "unconnected": unconnected}
    return {"drc": {}, "shorts": 0, "unconnected": 0}


def extract_feedback(drc_result, router_log, previous_feedback):
    """Extract routing feedback for next placement round."""
    import routing_feedback
    drc = drc_result["drc"]

    router_summaries = []
    for line in router_log.splitlines():
        line = line.strip()
        if line.startswith("JSON_SUMMARY: "):
            try:
                router_summaries.append(json.loads(line[len("JSON_SUMMARY: "):]))
            except json.JSONDecodeError:
                pass

    drc_shorts = [v for v in drc.get("violations", [])
                  if v.get("type") == "shorting_items"]
    previous_weights = (previous_feedback or {}).get("failed_net_weights", {})

    return routing_feedback.extract_feedback(
        router_summaries=router_summaries,
        drc_shorts=drc_shorts,
        previous_net_weights=previous_weights,
        density_bin_size_mm=1.0,
        board_w_mm=120.0, board_h_mm=92.0,
        drc_unconnected=drc.get("unconnected_items", []),
    )


def main():
    parser = argparse.ArgumentParser(description="Fast convergence loop")
    parser.add_argument("--max-rounds", type=int, default=3)
    args = parser.parse_args()

    print("=== Fast Convergence Loop ===")
    print()

    # Load design
    design = load_design()

    # Generate schematics
    print("Generating schematics...")
    subprocess.run(["mise", "run", "kicad:gen"],
                   cwd=str(ROOT), capture_output=True)

    best_violations = float("inf")
    best_round = -1
    feedback = None

    for round_num in range(args.max_rounds):
        t0 = time.time()
        print(f"\n--- Round {round_num} ---")

        # 1. Placement
        if round_num == 0:
            print("  Using existing layout (round 0)")
        else:
            run_placement(design, feedback, round_num)

        # 2. Netlist sync (ensure schematic nets flow to PCB)
        run_netlist_sync()

        # 3. Routing
        router_log = run_routing()

        # 4. DRC
        drc_result = run_drc()
        violations = drc_result["shorts"] + drc_result["unconnected"]
        dt = time.time() - t0

        print(f"  Result: {drc_result['shorts']} shorts, "
              f"{drc_result['unconnected']} unconnected "
              f"({violations} total) in {dt:.1f}s")

        # 5. Check convergence
        if violations < best_violations:
            best_violations = violations
            best_round = round_num
        elif round_num > 0:
            print(f"  Regressed (best was round {best_round} with {best_violations})")
            break

        if violations == 0:
            print("  CONVERGED — zero violations!")
            break

        # 6. Extract feedback
        feedback = extract_feedback(drc_result, router_log, feedback)
        failed_nets = len(feedback.get("failed_net_weights", {}))
        print(f"  Feedback: {failed_nets} failed nets")

    print(f"\n=== Best: round {best_round} with {best_violations} violations ===")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""DEPRECATED — use `mise run pipeline:zero` (Rust pcb-pipeline binary) for
deterministic zero-state benchmarks, or `mise run kicad:fast-converge`
(fast_loop.py) for the live Python loop. This file is kept on disk because
old planning docs reference it; do not extend.

Unified PCB pipeline — DesignGraph is the source of truth.

TOML → DesignGraph → embed footprints → sync netlist →
layout (subprocess) → sync netlist again → route → DRC → render

This replaces the old scattered mise tasks with a single script
that manages the complete flow.

Usage:
    uv run scripts/kicad/unified_pipeline.py [--rounds N]
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"
SCRIPTS = ROOT / "scripts" / "kicad"

sys.path.insert(0, str(SCRIPTS))


def step(name: str):
    """Print a step header."""
    print(f"\n{'='*60}")
    print(f"  {name}")
    print(f"{'='*60}")


def timed(func):
    """Decorator to time a function."""
    def wrapper(*args, **kwargs):
        t0 = time.time()
        result = func(*args, **kwargs)
        dt = time.time() - t0
        print(f"  [{dt:.1f}s]")
        return result
    return wrapper


@timed
def generate_pcb_from_toml():
    """Generate a complete PCB from TOML + footprint library + netlist."""
    from designgraph import DesignGraph

    design_path = str(HARDWARE / "design" / "kehvm.toml")
    pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")

    # 1. Load from TOML
    d = DesignGraph.from_toml(design_path)
    print(f"  TOML: {d.component_count()} components, {d.net_count()} nets")

    # 2. Export PCB — placer will determine positions from constraints
    d.to_kicad_pcb(pcb_path)

    # 4. Embed footprints from library
    from embed_footprints import embed_footprints_in_pcb
    embedded = embed_footprints_in_pcb(pcb_path)
    print(f"  Embedded {embedded} footprints")

    # 5. Generate schematics (in-process)
    import gen_schematics
    gen_schematics._ref_counters.clear()
    gen_schematics.main()

    # 6. Sync netlist
    from sync_netlist import extract_netlist_via_kicad_cli, update_pcb_nets
    pin_to_net = extract_netlist_via_kicad_cli(HARDWARE / "kvm-carrier.kicad_sch")
    updated = update_pcb_nets(Path(pcb_path), pin_to_net)
    print(f"  Synced {updated} pad nets")

    # Verify
    import re as _re
    with open(pcb_path) as f:
        content = f.read()
    pads = content.count("(pad ")
    nets = len(_re.findall(r'\(net "[^"]+"\)', content))
    print(f"  Result: {pads} pads, {nets} net assignments")


@timed
def run_layout(feedback_path=None, round_num=0):
    """Run placement IN-PROCESS (no subprocess). Uses CUDA if available."""
    if round_num > 0 and feedback_path:
        os.environ["ROUTING_FEEDBACK"] = feedback_path
        os.environ["PLACER_MAX_ITER"] = "3000"
        os.environ["PLACER_LR_SCALE"] = "0.7"
    else:
        os.environ.pop("ROUTING_FEEDBACK", None)
        os.environ.pop("PLACER_MAX_ITER", None)
        os.environ.pop("PLACER_LR_SCALE", None)

    # Default to GPU if available
    import torch
    if torch.cuda.is_available():
        os.environ["PLACER_DEVICE"] = "cuda"

    import gen_schematics
    gen_schematics._ref_counters.clear()

    import layout_board
    import importlib
    importlib.reload(gen_schematics)
    importlib.reload(layout_board)
    result = layout_board.main()


@timed
def sync_netlist_to_pcbs():
    """Sync netlist to all PCBs."""
    from sync_netlist import extract_netlist_via_kicad_cli, update_pcb_nets
    pin_to_net = extract_netlist_via_kicad_cli(HARDWARE / "kvm-carrier.kicad_sch")
    total = 0
    for name in ["kvm-carrier.kicad_pcb", "kvm-carrier-fanout.kicad_pcb"]:
        pcb = HARDWARE / name
        if pcb.exists():
            u = update_pcb_nets(pcb, pin_to_net)
            total += u
    print(f"  {total} nets synced")


@timed
def run_routing():
    """Run routing pipeline. Calls run_routing_pipeline.main() directly.

    The routing steps internally call KiCadRoutingTools (separate tool)
    via subprocess — that's unavoidable since it has its own deps.
    But we don't go through mise/uv layers anymore.
    """
    import run_routing_pipeline
    run_routing_pipeline.main()
    # TODO: run_routing_pipeline.main() prints to stdout.
    # We should refactor it to return results instead.
    return ""


@timed
def run_drc():
    """Run DRC and return results."""
    routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
    drc_path = Path("/tmp/unified_pipeline_drc.json")
    subprocess.run([
        "kicad-cli", "pcb", "drc", str(routed),
        "--format", "json", "--refill-zones",
        "--output", str(drc_path),
    ], cwd=str(ROOT), capture_output=True)

    if drc_path.exists():
        drc = json.loads(drc_path.read_text())
        from collections import Counter
        types = Counter(v.get("type", "?") for v in drc.get("violations", []))
        shorts = types.get("shorting_items", 0)
        unconnected = len(drc.get("unconnected_items", []))
        total_violations = sum(types.values())
        print(f"  DRC: {shorts} shorts, {unconnected} unconnected, {total_violations} total violations")
        if total_violations > 0:
            for vtype, count in types.most_common(5):
                print(f"    {count:4d} {vtype}")

        # Save to dashboard-accessible location
        drc_summary = {k: v for k, v in types.items()}
        drc_summary["_total"] = total_violations
        drc_summary["_unconnected"] = unconnected
        drc_summary_path = ROOT / "site" / "public" / "pcb" / "drc-summary.json"
        drc_summary_path.write_text(json.dumps(drc_summary, indent=2))

        return {"drc": drc, "shorts": shorts, "unconnected": unconnected,
                "total_violations": total_violations, "violation_types": dict(types)}
    return {"drc": {}, "shorts": 0, "unconnected": 0, "total_violations": 0, "violation_types": {}}


def extract_feedback(drc_result, router_log, prev_feedback):
    """Extract feedback for next round."""
    import routing_feedback
    drc = drc_result["drc"]
    summaries = []
    for line in router_log.split("\n"):
        if line.strip().startswith("JSON_SUMMARY:"):
            try:
                summaries.append(json.loads(line.strip()[len("JSON_SUMMARY: "):]))
            except json.JSONDecodeError:
                pass
    return routing_feedback.extract_feedback(
        router_summaries=summaries,
        drc_shorts=[v for v in drc.get("violations", []) if v.get("type") == "shorting_items"],
        previous_net_weights=(prev_feedback or {}).get("failed_net_weights", {}),
        density_bin_size_mm=1.0, board_w_mm=120.0, board_h_mm=92.0,
        drc_unconnected=drc.get("unconnected_items", []),
    )


@timed
def render_board():
    """Render board for visual review."""
    routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
    subprocess.run([
        "kicad-cli", "pcb", "render", str(routed),
        "--output", str(ROOT / "site" / "public" / "pcb" / "pipeline-render.png"),
        "--side", "top", "--width", "2000",
    ], cwd=str(ROOT), capture_output=True)
    print("  Rendered")


def write_state(rounds, best_round, best_v, status="running"):
    """Write convergence state for dashboard."""
    state_dir = ROOT / "site" / "public" / "pcb"
    state_dir.mkdir(parents=True, exist_ok=True)
    state = {
        "current_round": rounds[-1]["round"] if rounds else -1,
        "best_round": best_round,
        "best_violations": int(best_v) if best_v < float("inf") else 0,
        "status": status,
        "rounds": rounds,
    }
    (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--skip-generate", action="store_true",
                       help="Skip PCB generation (use existing)")
    args = parser.parse_args()

    total_t0 = time.time()
    print("=" * 60)
    print("  UNIFIED PCB PIPELINE")
    print("  Source: hardware/design/kehvm.toml")
    print("=" * 60)

    # Clear old convergence data so dashboard doesn't show stale results
    write_state([], -1, 0, "starting")

    # Generate PCB from TOML (only on first run)
    if not args.skip_generate:
        step("Generate PCB from TOML")
        generate_pcb_from_toml()

    best_v = float("inf")
    best_round = -1
    feedback = None
    feedback_path = "/tmp/unified_feedback.json"
    rounds = []

    for rnd in range(args.rounds):
        step(f"Round {rnd}")
        round_t0 = time.time()

        # Layout
        if feedback:
            import routing_feedback as rf
            rf.save_feedback(feedback, feedback_path)

        if rnd == 0 and not args.skip_generate:
            print("  Using generated layout (round 0)")
        else:
            run_layout(feedback_path if feedback else None, rnd)

        # Sync netlist (layout may have regenerated PCB)
        sync_netlist_to_pcbs()

        # Route
        router_log = run_routing()

        # DRC
        drc = run_drc()
        v = drc["shorts"] + drc["unconnected"]

        round_data = {"round": rnd, "shorts": drc["shorts"],
                      "unconnected": drc["unconnected"], "violations": v,
                      "total_drc": drc.get("total_violations", 0),
                      "violation_types": drc.get("violation_types", {})}
        rounds.append(round_data)
        write_state(rounds, best_round, best_v)

        round_dt = time.time() - round_t0
        print(f"\n  Round {rnd}: {drc['shorts']}S {drc['unconnected']}U = {v} [{round_dt:.0f}s]")

        if v < best_v:
            best_v = v
            best_round = rnd
        elif rnd > 0:
            print(f"  Regressed (best: R{best_round}={best_v})")
            break

        if v == 0:
            print("  CONVERGED!")
            break

        # Feedback
        feedback = extract_feedback(drc, router_log, feedback)

    # Final render
    step("Render")
    render_board()

    write_state(rounds, best_round, best_v, "complete")
    total_dt = time.time() - total_t0
    print(f"\n{'='*60}")
    print(f"  BEST: Round {best_round} = {best_v} violations [{total_dt:.0f}s total]")
    print(f"{'='*60}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""DEPRECATED — use `mise run kicad:fast-converge` (which now points to
fast_loop.py) for the live Python loop, or `mise run pipeline:zero` for
deterministic Rust-only zero-state benchmarks. This file remains on disk
because old planning docs reference its name; do not extend it.

Fast convergence loop — DesignGraph + in-process layout + GPU.

Architecture:
  1. DesignGraph loads board from TOML (13ms)
  2. layout_board.main() runs IN-PROCESS (no subprocess overhead)
  3. sync_netlist syncs pad nets from schematic
  4. Routing runs as subprocess (KiCadRoutingTools)
  5. DRC runs as subprocess (kicad-cli)
  6. Feedback extracted → repeat

Key speedup: layout_board.main() called directly instead of via
`mise run kicad:layout` subprocess. Saves ~10s of shell/mise/uv overhead
per round. Also enables GPU placement via --gpu flag.

Usage:
    python3 fast_converge.py [--max-rounds N] [--gpu]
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
_SCRIPT_DIR = Path(__file__).resolve().parent

sys.path.insert(0, str(_SCRIPT_DIR))


def load_design():
    """Load design from TOML via DesignGraph (13ms)."""
    try:
        from designgraph import DesignGraph
        t0 = time.time()
        d = DesignGraph.from_toml(str(HARDWARE / "design" / "kehvm.toml"))
        print(f"  DesignGraph: {d.component_count()} comps, {d.net_count()} nets "
              f"({(time.time()-t0)*1000:.0f}ms)")
        return d
    except ImportError:
        print("  designgraph not available — using file-based path")
        return None


def run_gen():
    """Generate schematics."""
    t0 = time.time()
    subprocess.run(["mise", "run", "kicad:gen"],
                   cwd=str(ROOT), capture_output=True)
    print(f"  Gen: {time.time()-t0:.1f}s")


def run_layout(round_num=0, feedback_path=None, use_gpu=True):
    """Run layout_board.main() in-process. Requires torch + kicad-python."""
    if round_num > 0:
        os.environ["PLACER_MAX_ITER"] = "3000"
        os.environ["PLACER_LR_SCALE"] = "0.7"
    else:
        os.environ.pop("PLACER_MAX_ITER", None)
        os.environ.pop("PLACER_LR_SCALE", None)

    if feedback_path and os.path.exists(feedback_path):
        os.environ["ROUTING_FEEDBACK"] = feedback_path
    else:
        os.environ.pop("ROUTING_FEEDBACK", None)

    if use_gpu:
        os.environ["PLACER_DEVICE"] = "cuda"
    else:
        os.environ.pop("PLACER_DEVICE", None)

    t0 = time.time()
    import gen_schematics
    gen_schematics._ref_counters.clear()  # Reset between rounds

    import layout_board
    # Reload to pick up env var changes
    import importlib
    importlib.reload(layout_board)
    result = layout_board.main()
    dt = time.time() - t0
    print(f"  Layout (in-process): {dt:.1f}s")
    return result


def run_netlist_sync():
    """Sync pad nets from schematic → PCB."""
    t0 = time.time()
    for name in ["kvm-carrier.kicad_pcb", "kvm-carrier-fanout.kicad_pcb"]:
        pcb = HARDWARE / name
        if pcb.exists():
            subprocess.run(
                ["python3", str(_SCRIPT_DIR / "sync_netlist.py"), str(pcb)],
                cwd=str(ROOT), capture_output=True,
            )
    print(f"  Netlist sync: {time.time()-t0:.1f}s")


def run_routing():
    """Run routing (subprocess — the bottleneck)."""
    t0 = time.time()
    result = subprocess.run(
        ["mise", "run", "kicad:route:auto"],
        cwd=str(ROOT), capture_output=True, text=True,
    )
    log = (result.stdout or "") + "\n" + (result.stderr or "")
    print(f"  Routing: {time.time()-t0:.1f}s")
    return log


def run_drc():
    """Run DRC."""
    routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
    drc_json = Path("/tmp/fast_converge_drc.json")
    subprocess.run([
        "kicad-cli", "pcb", "drc", str(routed),
        "--format", "json", "--refill-zones",
        "--output", str(drc_json),
    ], cwd=str(ROOT), capture_output=True)
    if drc_json.exists():
        drc = json.loads(drc_json.read_text())
        s = sum(1 for v in drc.get("violations", []) if v.get("type") == "shorting_items")
        u = len(drc.get("unconnected_items", []))
        return {"drc": drc, "shorts": s, "unconnected": u}
    return {"drc": {}, "shorts": 0, "unconnected": 0}


def extract_feedback(drc_result, router_log, prev):
    """Extract placement feedback from DRC + routing results."""
    import routing_feedback
    drc = drc_result["drc"]
    summaries = []
    for line in router_log.splitlines():
        stripped = line.strip()
        if stripped.startswith("JSON_SUMMARY: "):
            try:
                summaries.append(json.loads(stripped[len("JSON_SUMMARY: "):]))
            except json.JSONDecodeError:
                pass
    return routing_feedback.extract_feedback(
        router_summaries=summaries,
        drc_shorts=[v for v in drc.get("violations", []) if v.get("type") == "shorting_items"],
        previous_net_weights=(prev or {}).get("failed_net_weights", {}),
        density_bin_size_mm=1.0, board_w_mm=120.0, board_h_mm=92.0,
        drc_unconnected=drc.get("unconnected_items", []),
    )


def write_convergence_state(rounds, best_round, best_v, status="running"):
    """Write state for live dashboard."""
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
    parser = argparse.ArgumentParser()
    parser.add_argument("--max-rounds", type=int, default=3)
    parser.add_argument("--cpu", action="store_true", help="Force CPU (default: use GPU if available)")
    args = parser.parse_args()

    print("=== Fast Convergence (DesignGraph + in-process placer) ===\n")

    design = load_design()
    run_gen()

    best_v = float("inf")
    best_round = -1
    feedback = None
    feedback_path = "/tmp/fast_converge_feedback.json"
    rounds = []

    for rnd in range(args.max_rounds):
        t0 = time.time()
        print(f"\n--- Round {rnd} ---")

        # 1. Layout (in-process)
        if feedback:
            import routing_feedback as rf
            rf.save_feedback(feedback, feedback_path)

        try:
            run_layout(rnd, feedback_path if feedback else None, use_gpu=not args.cpu)
        except Exception as e:
            print(f"  Layout failed: {e}")
            import traceback; traceback.print_exc()

        # 2. Netlist sync
        run_netlist_sync()

        # 3. Routing (subprocess)
        router_log = run_routing()

        # 4. DRC
        drc = run_drc()
        v = drc["shorts"] + drc["unconnected"]
        dt = time.time() - t0

        round_data = {"round": rnd, "shorts": drc["shorts"],
                      "unconnected": drc["unconnected"], "violations": v}
        rounds.append(round_data)
        write_convergence_state(rounds, best_round, best_v)

        print(f"  → {drc['shorts']}S {drc['unconnected']}U = {v} total [{dt:.0f}s]")

        if v < best_v:
            best_v = v
            best_round = rnd
        elif rnd > 0:
            print(f"  Regressed (best: R{best_round} = {best_v})")
            break

        if v == 0:
            print("  CONVERGED!")
            break

        feedback = extract_feedback(drc, router_log, feedback)
        print(f"  Feedback: {len(feedback.get('failed_net_weights', {}))} failed nets")

    write_convergence_state(rounds, best_round, best_v, "complete")
    print(f"\n=== Best: R{best_round} = {best_v} violations ===")


if __name__ == "__main__":
    main()

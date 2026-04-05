#!/usr/bin/env python3
"""Fast placement-routing loop. DesignGraph is the sole data model.

1. Load from TOML (13ms)
2. Place components using analytical placer (PyTorch, ~30s)
3. Route using Rust router binary (<1s)
4. Export to KiCad for DRC (~5s)
5. Feedback → repeat

No KiCad input files. No subprocess nesting. No seeding from old layouts.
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


def log(msg: str):
    print(msg, flush=True)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3)
    args = parser.parse_args()

    log("=== FAST LOOP ===")
    total_t0 = time.time()

    # 1. Load design from TOML
    t0 = time.time()
    from designgraph import DesignGraph
    design = DesignGraph.from_toml(str(HARDWARE / "design" / "kehvm.toml"))
    log(f"[{time.time()-t0:.3f}s] Loaded: {design.component_count()} components, {design.net_count()} nets")

    # 2. Generate schematics (needed for netlist sync later)
    t0 = time.time()
    import gen_schematics
    gen_schematics._ref_counters.clear()
    gen_schematics.main()
    log(f"[{time.time()-t0:.1f}s] Schematics generated")

    # 3. Export fresh PCB with embedded footprints + synced netlist
    t0 = time.time()
    pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")
    design.to_kicad_pcb(pcb_path)
    from embed_footprints import embed_footprints_in_pcb
    embed_footprints_in_pcb(pcb_path)
    from sync_netlist import extract_netlist_via_kicad_cli, update_pcb_nets
    pin_to_net = extract_netlist_via_kicad_cli(HARDWARE / "kvm-carrier.kicad_sch")
    update_pcb_nets(Path(pcb_path), pin_to_net)
    log(f"[{time.time()-t0:.1f}s] PCB generated (footprints + netlist)")

    best_v = float("inf")
    best_round = -1
    feedback = None
    feedback_path = "/tmp/fast_loop_feedback.json"

    for rnd in range(args.rounds):
        round_t0 = time.time()
        log(f"\n--- Round {rnd} ---")

        # 4. Place components (in-process, PyTorch)
        t0 = time.time()
        if rnd > 0 and feedback:
            os.environ["ROUTING_FEEDBACK"] = feedback_path
            os.environ["PLACER_MAX_ITER"] = "3000"
            os.environ["PLACER_LR_SCALE"] = "0.7"
            import routing_feedback as rf
            rf.save_feedback(feedback, feedback_path)
        else:
            os.environ.pop("ROUTING_FEEDBACK", None)
            os.environ.pop("PLACER_MAX_ITER", None)
            os.environ.pop("PLACER_LR_SCALE", None)

        import layout_board
        import importlib
        importlib.reload(gen_schematics)
        gen_schematics._ref_counters.clear()
        importlib.reload(layout_board)
        layout_board.main()
        log(f"[{time.time()-t0:.1f}s] Placement done")

        # 5. Sync netlist to placed PCB + fanout
        t0 = time.time()
        for name in ["kvm-carrier.kicad_pcb", "kvm-carrier-fanout.kicad_pcb"]:
            p = HARDWARE / name
            if p.exists():
                update_pcb_nets(p, pin_to_net)
        log(f"[{time.time()-t0:.1f}s] Netlist synced")

        # 6. Route using Rust router on the placed PCB
        t0 = time.time()
        # For now, still use KiCadRoutingTools because our Rust router
        # doesn't handle BGA fanout, diff pairs, or power planes yet.
        # TODO: replace with Rust router once it supports these features.
        import run_routing_pipeline
        importlib.reload(run_routing_pipeline)
        run_routing_pipeline.main()
        log(f"[{time.time()-t0:.1f}s] Routing done")

        # 7. DRC
        t0 = time.time()
        routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
        drc_path = Path("/tmp/fast_loop_drc.json")
        subprocess.run([
            "kicad-cli", "pcb", "drc", str(routed),
            "--format", "json", "--refill-zones",
            "--output", str(drc_path),
        ], capture_output=True)

        from collections import Counter
        drc = json.loads(drc_path.read_text()) if drc_path.exists() else {}
        types = Counter(v.get("type", "?") for v in drc.get("violations", []))
        shorts = types.get("shorting_items", 0)
        unconnected = len(drc.get("unconnected_items", []))
        total_drc = sum(types.values())
        v = shorts + unconnected
        log(f"[{time.time()-t0:.1f}s] DRC: {shorts}S {unconnected}U = {v} actionable, {total_drc} total")
        for vtype, count in types.most_common(5):
            log(f"  {count:4d} {vtype}")

        # Write dashboard state
        state_dir = ROOT / "site" / "public" / "pcb"
        state_dir.mkdir(parents=True, exist_ok=True)
        state = {
            "current_round": rnd,
            "best_round": best_round,
            "best_violations": int(best_v) if best_v < float("inf") else v,
            "status": "running",
            "rounds": [],
        }
        (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

        round_dt = time.time() - round_t0
        log(f"  Round {rnd}: {v} violations [{round_dt:.0f}s]")

        if v < best_v:
            best_v = v
            best_round = rnd
        elif rnd > 0:
            log(f"  Regressed (best: R{best_round}={best_v})")
            break

        if v == 0:
            log("  CONVERGED!")
            break

        # 8. Extract feedback
        import routing_feedback
        summaries = []  # TODO: capture from routing output
        feedback = routing_feedback.extract_feedback(
            router_summaries=summaries,
            drc_shorts=[v for v in drc.get("violations", []) if v.get("type") == "shorting_items"],
            previous_net_weights=(feedback or {}).get("failed_net_weights", {}),
            density_bin_size_mm=1.0, board_w_mm=120.0, board_h_mm=92.0,
            drc_unconnected=drc.get("unconnected_items", []),
        )
        log(f"  Feedback: {len(feedback.get('failed_net_weights', {}))} failed nets")

    # Final state
    state["status"] = "complete"
    state["best_violations"] = int(best_v)
    state["best_round"] = best_round
    (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

    total_dt = time.time() - total_t0
    log(f"\n=== BEST: R{best_round} = {best_v} violations [{total_dt:.0f}s total] ===")


if __name__ == "__main__":
    main()

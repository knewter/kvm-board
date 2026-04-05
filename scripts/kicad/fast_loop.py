#!/usr/bin/env python3
"""Fast placement-routing loop. DesignGraph is the sole data model.

1. Load from TOML via Rust DesignGraph (13ms)
2. Place components using analytical placer (PyTorch CUDA, ~5s)
3. Legalize — resolve overlaps (push-apart, <1s)
4. Export to KiCad PCB (embed footprints + sync netlist)
5. Route using Rust router (<1s)
6. DRC via kicad-cli (~2s)
7. Feedback → repeat

No KiCad input files. No subprocess nesting. No seeding from old layouts.
"""
from __future__ import annotations

import json
import os
import re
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


def legalize_positions(
    positions: dict[str, tuple[float, float]],
    comp_widths: dict[str, float],
    comp_heights: dict[str, float],
    board_w: float,
    board_h: float,
    fixed_refs: set[str],
    clearance: float | None = None,
) -> dict[str, tuple[float, float]]:
    """Run greedy legalization on placer output positions.

    Converts positions (center-based) to PlacementState (top-left-based),
    runs legalize_greedy, then converts back.
    """
    from constraints import ManufacturingConstraint
    from placer.occupied import PlacementState
    from placer.legalize import legalize_greedy, legalize, LegalizationError

    mfg = ManufacturingConstraint()
    state = PlacementState(board_w, board_h, mfg)

    # Register all components (convert center → top-left)
    for ref, (cx, cy) in positions.items():
        w = comp_widths.get(ref, 1.0)
        h = comp_heights.get(ref, 1.0)
        x = cx - w / 2
        y = cy - h / 2
        state.place(ref, x, y, w, h, fixed=(ref in fixed_refs))

    # Run greedy legalization first (single pass, guarantees zero overlaps)
    result = legalize_greedy(state, clearance=clearance)
    log(f"    Greedy: {result.iterations} iters, {result.total_displacement:.1f}mm displacement")

    if not result.ok:
        # Fall back to iterative push-apart
        try:
            result2 = legalize(state, max_iterations=500, stall_window=50)
            log(f"    Push-apart: {result2.iterations} iters, {result2.total_displacement:.1f}mm displacement")
        except LegalizationError as e:
            log(f"    Legalization incomplete: {len(e.violations)} remaining overlaps")

    # Extract updated positions (convert top-left → center)
    out = {}
    for r in state.occupied:
        cx = r.x + r.w / 2
        cy = r.y + r.h / 2
        out[r.name] = (cx, cy)

    return out


def extract_traces_from_pcb(pcb_path: str) -> list[str]:
    """Extract (segment ...) lines from a KiCad PCB file."""
    traces = []
    with open(pcb_path) as f:
        for line in f:
            stripped = line.strip()
            if stripped.startswith("(segment "):
                traces.append(line)
            elif stripped.startswith("(via "):
                traces.append(line)
    return traces


def inject_traces_into_pcb(pcb_path: str, traces: list[str]):
    """Inject trace/via lines into a KiCad PCB file before the closing paren."""
    with open(pcb_path) as f:
        content = f.read()

    # Insert traces before the final closing paren
    last_paren = content.rfind(")")
    if last_paren >= 0:
        content = content[:last_paren] + "\n" + "".join(traces) + "\n)\n"

    with open(pcb_path, "w") as f:
        f.write(content)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--skip-route", action="store_true", help="Skip routing (placement + DRC only)")
    parser.add_argument("--skip-legalize", action="store_true", help="Skip legalization")
    args = parser.parse_args()

    log("=== FAST LOOP ===")
    total_t0 = time.time()

    # Dashboard state directory
    state_dir = ROOT / "site" / "public" / "pcb"
    state_dir.mkdir(parents=True, exist_ok=True)

    # Pipeline progress for /dev page
    progress = {"started_at": total_t0, "status": "running", "steps": [], "renders": []}
    progress_path = state_dir / "pipeline-progress.json"

    def emit_step(name: str, tool: str, status: str = "running", details: dict | None = None):
        step = {"name": name, "tool": tool, "status": status,
                "started_at": time.time(), "details": details or {}}
        progress["steps"].append(step)
        progress_path.write_text(json.dumps(progress, indent=2))

    def complete_step(name: str, details: dict | None = None):
        for s in reversed(progress["steps"]):
            if s["name"] == name:
                s["status"] = "done"
                s["completed_at"] = time.time()
                if details:
                    s["details"].update(details)
                break
        progress_path.write_text(json.dumps(progress, indent=2))

    def emit_render(filename: str, label: str):
        progress["renders"].append({
            "filename": filename, "label": label,
            "step": label, "timestamp": time.time(),
        })
        progress_path.write_text(json.dumps(progress, indent=2))

    # Clear old state
    (state_dir / "convergence_state.json").write_text(json.dumps({
        "status": "starting", "current_round": 0, "best_round": -1,
        "best_violations": 0, "rounds": [],
    }, indent=2))

    # 1. Load design from TOML via Rust DesignGraph
    t0 = time.time()
    from designgraph import DesignGraph
    log(f"[{time.time()-t0:.3f}s] DesignGraph imported")

    # 2. Generate schematics (needed for netlist sync via kicad-cli)
    t0 = time.time()
    import gen_schematics
    gen_schematics._ref_counters.clear()
    gen_schematics.main()
    log(f"[{time.time()-t0:.1f}s] Schematics generated")

    # 3. Build PlacerInput from TOML (component sizes, constraints, BGA info)
    t0 = time.time()
    from designgraph_bridge import PlacerInput
    from board_config import BoardConfig
    cfg = BoardConfig()

    pi = PlacerInput.from_toml(
        str(HARDWARE / "design" / "kehvm.toml"),
        str(HARDWARE / "constraints.toml"),
    )
    log(f"[{time.time()-t0:.3f}s] PlacerInput: {len(pi.comp_refs)} components, {len(pi.bga_indices)} BGAs")

    # 4. Extract netlist once (used for all rounds)
    t0 = time.time()
    from sync_netlist import extract_netlist_via_kicad_cli, update_pcb_nets
    pin_to_net = extract_netlist_via_kicad_cli(HARDWARE / "kvm-carrier.kicad_sch")
    log(f"[{time.time()-t0:.1f}s] Netlist extracted ({len(pin_to_net)} pin-net mappings)")

    # Build component size lookup for legalization
    comp_widths = {ref: pi.comp_widths[i] for i, ref in enumerate(pi.comp_refs)}
    comp_heights = {ref: pi.comp_heights[i] for i, ref in enumerate(pi.comp_refs)}

    # Fixed refs (edge connectors + module headers)
    fixed_refs = set()
    for ec in pi.edge_constraints:
        fixed_refs.add(ec.get("ref", ""))
    for mc in pi.module_constraints:
        for h in mc.get("headers", []):
            fixed_refs.add(h)

    # Rust router binary
    rust_router = str(ROOT / "target" / "release" / "route")
    design_toml = str(HARDWARE / "design" / "kehvm.toml")

    best_v = float("inf")
    best_round = -1
    feedback = None
    pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")

    for rnd in range(args.rounds):
        round_t0 = time.time()
        log(f"\n--- Round {rnd} ---")

        # 5. Place components (in-process, PyTorch CUDA, DesignGraph-native)
        emit_step(f"R{rnd} Placement", "placer")
        t0 = time.time()
        from place_from_designgraph import place
        positions = place(pi, cfg)
        log(f"[{time.time()-t0:.1f}s] Placement: {len(positions)} components")
        complete_step(f"R{rnd} Placement", {"components": len(positions)})

        # 6. Legalize — resolve overlaps
        if not args.skip_legalize:
            emit_step(f"R{rnd} Legalization", "legalize")
            t0 = time.time()
            positions = legalize_positions(
                positions, comp_widths, comp_heights,
                cfg.width, cfg.height, fixed_refs,
                clearance=1.5,  # 1.5mm clearance to avoid solder_mask_bridge
            )
            log(f"[{time.time()-t0:.1f}s] Legalization done")
            complete_step(f"R{rnd} Legalization")

        # 7. Export PCB from DesignGraph with legalized positions
        # Positions from placer are board-relative (0,0 = top-left of board).
        # DesignGraph exports to KiCad page coordinates, so add board origin offset.
        t0 = time.time()
        ox, oy = cfg.origin_x, cfg.origin_y
        design_fresh = DesignGraph.from_toml(str(HARDWARE / "design" / "kehvm.toml"))
        for ref, (x, y) in positions.items():
            design_fresh.set_position(ref, x + ox, y + oy, 0.0)
        design_fresh.to_kicad_pcb(pcb_path)

        # Embed real footprints from KiCad library
        from embed_footprints import embed_footprints_in_pcb
        embed_footprints_in_pcb(pcb_path)

        # Sync netlist into PCB
        update_pcb_nets(Path(pcb_path), pin_to_net)
        log(f"[{time.time()-t0:.1f}s] PCB exported (footprints + netlist)")

        # Render after placement
        render_name = f"round-{rnd}-placed.png"
        render_path = str(state_dir / render_name)
        subprocess.run([
            "kicad-cli", "pcb", "render", pcb_path,
            "-o", render_path, "--width", "1600", "--height", "1200",
        ], capture_output=True, timeout=30)
        emit_render(render_name, f"R{rnd} placed")

        # 8. Route using Rust router
        if not args.skip_route:
            emit_step(f"R{rnd} Routing", "router")
            t0 = time.time()
            rust_out = "/tmp/rust-routed-loop.kicad_pcb"
            result = subprocess.run(
                [rust_router, design_toml, rust_out, "--positions", pcb_path],
                capture_output=True, text=True, timeout=30,
            )
            n_traces = 0
            if result.returncode == 0:
                traces = extract_traces_from_pcb(rust_out)
                if traces:
                    inject_traces_into_pcb(pcb_path, traces)
                    n_traces = len(traces)
                    log(f"[{time.time()-t0:.1f}s] Routing: {n_traces} traces injected")
                else:
                    log(f"[{time.time()-t0:.1f}s] Routing: no traces produced")
            else:
                log(f"[{time.time()-t0:.1f}s] Routing FAILED: {result.stderr[:200]}")
            if result.stderr:
                for line in result.stderr.splitlines():
                    if "Routed:" in line or "Failed:" in line or "Iterations:" in line:
                        log(f"    {line.strip()}")
            complete_step(f"R{rnd} Routing", {"traces": n_traces})

        # 9. DRC
        emit_step(f"R{rnd} DRC", "drc")
        t0 = time.time()
        drc_path = Path("/tmp/fast_loop_drc.json")
        subprocess.run([
            "kicad-cli", "pcb", "drc", pcb_path,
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
        for vtype, count in types.most_common(10):
            log(f"  {count:4d} {vtype}")
        complete_step(f"R{rnd} DRC", {
            "shorts": shorts, "unconnected": unconnected,
            "total_violations": total_drc,
            "breakdown": dict(types.most_common(10)),
        })

        # Copy DRC results for dashboard
        import shutil
        shutil.copy2(str(drc_path), str(state_dir / "drc-results.json"))

        # Write dashboard state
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

        # 10. Extract feedback for next round
        import routing_feedback
        summaries = []
        feedback = routing_feedback.extract_feedback(
            router_summaries=summaries,
            drc_shorts=[vi for vi in drc.get("violations", []) if vi.get("type") == "shorting_items"],
            previous_net_weights=(feedback or {}).get("failed_net_weights", {}),
            density_bin_size_mm=1.0, board_w_mm=cfg.width, board_h_mm=cfg.height,
            drc_unconnected=drc.get("unconnected_items", []),
        )
        log(f"  Feedback: {len(feedback.get('failed_net_weights', {}))} failed nets")

    # Final state
    state["status"] = "complete"
    state["best_violations"] = int(best_v)
    state["best_round"] = best_round
    (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

    progress["status"] = "complete"
    progress_path.write_text(json.dumps(progress, indent=2))

    total_dt = time.time() - total_t0
    log(f"\n=== BEST: R{best_round} = {best_v} violations [{total_dt:.0f}s total] ===")


if __name__ == "__main__":
    main()

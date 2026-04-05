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


def extract_netlist_from_toml(design_path: Path) -> dict[tuple[str, str], str]:
    """Build pin-to-net mapping directly from design TOML.

    Returns {(component_ref, pin_number): net_name}.
    No schematic generation or kicad-cli needed.
    """
    import tomllib

    with open(design_path, "rb") as f:
        board = tomllib.load(f)

    pin_to_net: dict[tuple[str, str], str] = {}

    # Process subcircuit imports
    for alias, rel in board.get("imports", {}).items():
        sub_path = design_path.parent / rel
        if not sub_path.exists():
            continue
        with open(sub_path, "rb") as f:
            sub = tomllib.load(f)

        for net_def in sub.get("net", []):
            net_name = net_def["name"]
            port = net_def.get("port")
            resolved = port if port else f"/{alias}/{net_name}"

            for pin_ref in net_def.get("pins", []):
                parts = pin_ref.rsplit(".", 1)
                if len(parts) == 2:
                    pin_to_net[(parts[0], parts[1])] = resolved

    # Process top-level nets
    for net_def in board.get("net", []):
        net_name = net_def["name"]
        for pin_ref in net_def.get("pins", []):
            parts = pin_ref.rsplit(".", 1)
            if len(parts) == 2:
                pin_to_net[(parts[0], parts[1])] = net_name

    return pin_to_net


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
    parser = argparse.ArgumentParser(description="Fast placement-routing loop")
    parser.add_argument("design", nargs="?", default=None,
                        help="Path to design TOML (default: hardware/design/kehvm.toml)")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--skip-route", action="store_true", help="Skip routing (placement + DRC only)")
    parser.add_argument("--skip-legalize", action="store_true", help="Skip legalization")
    parser.add_argument("--clearance", type=float, default=None,
                        help="Component clearance in mm (default: from board config)")
    args = parser.parse_args()

    # Resolve design TOML path
    if args.design:
        design_toml = Path(args.design).resolve()
    else:
        design_toml = HARDWARE / "design" / "kehvm.toml"
    if not design_toml.exists():
        print(f"Error: design TOML not found: {design_toml}")
        sys.exit(1)

    # Derive other paths from design TOML location
    # Convention: design/<name>.toml → constraints.toml is in parent dir
    #             schematic is hardware/<board-name>.kicad_sch
    #             PCB output is hardware/<board-name>.kicad_pcb
    design_dir = design_toml.parent       # e.g. hardware/design/
    hw_dir = design_dir.parent            # e.g. hardware/
    constraints_toml = hw_dir / "constraints.toml"

    # Find the main schematic and PCB files
    # Look for .kicad_pro files to determine the project name, or find the
    # top-level schematic (the one without a parent sheet reference)
    import tomllib
    with open(design_toml, "rb") as f:
        board_info = tomllib.load(f).get("board", {})

    # Try to find project file to get the canonical name
    pro_files = list(hw_dir.glob("*.kicad_pro"))
    if pro_files:
        board_name = pro_files[0].stem
    else:
        board_name = board_info.get("name", design_toml.stem).lower().replace(" ", "-")

    sch_path = hw_dir / f"{board_name}.kicad_sch"
    pcb_path = str(hw_dir / f"{board_name}.kicad_pcb")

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

    # 1. Load board config from design TOML
    t0 = time.time()
    from board_config import BoardConfig
    cfg = BoardConfig.from_toml(design_toml, constraints_toml)
    log(f"  Board: {cfg.width}x{cfg.height}mm, {cfg.layers} layers")

    from designgraph import DesignGraph
    log(f"[{time.time()-t0:.3f}s] Config loaded")

    # 2. Build PlacerInput from TOML (component sizes, constraints, BGA info)
    t0 = time.time()
    from designgraph_bridge import PlacerInput

    pi = PlacerInput.from_toml(
        str(design_toml),
        str(constraints_toml) if constraints_toml.exists() else None,
    )
    log(f"[{time.time()-t0:.3f}s] PlacerInput: {len(pi.comp_refs)} components, {len(pi.bga_indices)} BGAs")

    # 3. Extract netlist directly from TOML (no schematic generation needed)
    t0 = time.time()
    from sync_netlist import update_pcb_nets
    pin_to_net = extract_netlist_from_toml(design_toml)
    log(f"[{time.time()-t0:.3f}s] Netlist from TOML: {len(pin_to_net)} pin-net mappings")

    # Component sizes for legalization
    comp_widths = {ref: pi.comp_widths[i] for i, ref in enumerate(pi.comp_refs)}
    comp_heights = {ref: pi.comp_heights[i] for i, ref in enumerate(pi.comp_refs)}

    # Edge connectors and module headers are fixed during legalization —
    # their positions are set by edge/module constraints in place(), and
    # legalization must not move them.
    fixed_refs: set[str] = set()
    ref_to_idx_k = {r: i for i, r in enumerate(pi.kicad_refs)}
    for ec in pi.edge_constraints:
        kref = ec.get("ref", "")
        if kref in ref_to_idx_k:
            fixed_refs.add(pi.comp_refs[ref_to_idx_k[kref]])
    for mc in pi.module_constraints:
        for href in mc.get("headers", []):
            if href in ref_to_idx_k:
                fixed_refs.add(pi.comp_refs[ref_to_idx_k[href]])

    # Rust router binary
    rust_router = str(ROOT / "target" / "release" / "route")

    # Clearance: CLI arg > config > default 1.0mm
    clearance = args.clearance if args.clearance is not None else cfg.min_component_clearance

    best_v = float("inf")
    best_round = -1
    feedback = None

    for rnd in range(args.rounds):
        round_t0 = time.time()
        log(f"\n--- Round {rnd} ---")

        # 5. Place components (in-process, PyTorch CUDA, DesignGraph-native)
        # Returns {ref: (x, y, rotation)}
        emit_step(f"R{rnd} Placement", "placer")
        t0 = time.time()
        from place_from_designgraph import place
        net_weights = feedback.get("failed_net_weights", {}) if feedback else {}
        placed = place(pi, cfg, net_weights=net_weights)
        log(f"[{time.time()-t0:.1f}s] Placement: {len(placed)} components")
        complete_step(f"R{rnd} Placement", {"components": len(placed)})

        # Split positions (for legalization) and rotations (preserved through)
        positions = {ref: (x, y) for ref, (x, y, _) in placed.items()}
        rotations = {ref: rot for ref, (_, _, rot) in placed.items()}

        # 6. Legalize — resolve overlaps (doesn't change rotations)
        if not args.skip_legalize:
            emit_step(f"R{rnd} Legalization", "legalize")
            t0 = time.time()
            positions = legalize_positions(
                positions, comp_widths, comp_heights,
                cfg.width, cfg.height, fixed_refs,
                clearance=clearance,
            )
            log(f"[{time.time()-t0:.1f}s] Legalization done")
            complete_step(f"R{rnd} Legalization")

        # 7. Export PCB from DesignGraph with legalized positions + rotations
        # Positions from placer are board-relative (0,0 = top-left of board).
        # DesignGraph exports to KiCad page coordinates, so add board origin offset.
        t0 = time.time()
        ox, oy = cfg.origin_x, cfg.origin_y
        design_fresh = DesignGraph.from_toml(str(design_toml))
        # Convert center coordinates to origin coordinates:
        # The placer works in center coords, but set_position sets the footprint
        # origin. For pin headers, origin ≠ center (origin is at pin 1).
        ref_to_idx_pi = {r: i for i, r in enumerate(pi.comp_refs)}
        for ref, (x, y) in positions.items():
            rot = rotations.get(ref, 0.0)
            # Subtract center offset so the component center ends up at (x, y)
            idx = ref_to_idx_pi.get(ref)
            if idx is not None:
                co_x, co_y = pi.comp_origin_offsets[idx]
                design_fresh.set_position(ref, x + ox - co_x, y + oy - co_y, rot)
            else:
                design_fresh.set_position(ref, x + ox, y + oy, rot)
        design_fresh.to_kicad_pcb(pcb_path)

        # Embed real footprints from KiCad library
        from embed_footprints import embed_footprints_in_pcb
        embed_footprints_in_pcb(pcb_path)

        # Sync netlist into PCB
        update_pcb_nets(Path(pcb_path), pin_to_net)
        log(f"[{time.time()-t0:.1f}s] PCB exported (footprints + netlist)")

        # Render after placement (skip intermediate rounds for speed)
        is_last_round = (rnd == args.rounds - 1)
        if is_last_round or rnd == 0:
            render_name = f"round-{rnd}-placed.png"
            subprocess.run([
                "kicad-cli", "pcb", "render", pcb_path,
                "-o", str(state_dir / render_name), "--width", "1600", "--height", "1200",
            ], capture_output=True, timeout=30)
            emit_render(render_name, f"R{rnd} placed")

        # 8. Route using Rust router (multi-layer with BGA fanout)
        routing_result = {"routed": 0, "failed": 0, "failed_nets": [], "vias": 0, "traces": 0}
        if not args.skip_route:
            emit_step(f"R{rnd} Routing", "router")
            t0 = time.time()
            rust_out = f"/tmp/{board_name}-rust-routed.kicad_pcb"
            result = subprocess.run(
                [rust_router, str(design_toml), rust_out,
                 "--positions", pcb_path, "--multilayer"],
                capture_output=True, text=True, timeout=60,
            )
            if result.returncode == 0 and Path(rust_out).exists():
                # Extract traces from Rust router output and inject into our PCB
                traces = extract_traces_from_pcb(rust_out)
                if traces:
                    inject_traces_into_pcb(pcb_path, traces)
                # Parse routing summary from stderr
                for line in (result.stderr or "").splitlines():
                    if "Routed:" in line:
                        try: routing_result["traces"] = int(line.split(":")[1].strip().split()[0])
                        except: pass
                    elif "Vias:" in line:
                        try: routing_result["vias"] = int(line.split(":")[1].strip())
                        except: pass
                    elif "Failed:" in line and "nets" in line:
                        try: routing_result["failed"] = int(line.split(":")[1].strip().split()[0])
                        except: pass
                    elif line.strip().startswith("- "):
                        routing_result["failed_nets"].append(line.strip()[2:])
                routing_result["routed"] = routing_result["traces"]
                n_failed = routing_result["failed"]
                log(f"[{time.time()-t0:.1f}s] Rust router: {len(traces)} traces, "
                    f"{routing_result['vias']} vias, {n_failed} failed nets")
                if routing_result["failed_nets"]:
                    log(f"    Failed: {', '.join(routing_result['failed_nets'][:8])}")
            else:
                log(f"[{time.time()-t0:.1f}s] Routing FAILED: {(result.stderr or '')[:200]}")
            complete_step(f"R{rnd} Routing", {
                "traces": routing_result["traces"],
                "vias": routing_result["vias"],
                "failed": routing_result["failed"],
            })

        # 9. DRC — traces are injected into the placed PCB directly
        emit_step(f"R{rnd} DRC", "drc")
        t0 = time.time()
        drc_target = pcb_path
        drc_path = Path(f"/tmp/{board_name}-drc.json")
        subprocess.run([
            "kicad-cli", "pcb", "drc", drc_target,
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

        # Update progress with DRC data (dashboard reads d.drc.*)
        import shutil
        shutil.copy2(str(drc_path), str(state_dir / "drc-results.json"))
        progress["drc"] = {
            "shorts": shorts, "unconnected": unconnected,
            "violations": total_drc,
        }
        progress_path.write_text(json.dumps(progress, indent=2))

        # Render + 3D only on first and last rounds
        if is_last_round or rnd == 0:
            render_name2 = f"round-{rnd}-routed.png"
            subprocess.run([
                "kicad-cli", "pcb", "render", drc_target,
                "-o", str(state_dir / render_name2), "--width", "1600", "--height", "1200",
            ], capture_output=True, timeout=30)
            emit_render(render_name2, f"R{rnd} routed")

            emit_step(f"R{rnd} 3D Export", "render")
            glb_path = str(state_dir / "pipeline-board.glb")
            glb_result = subprocess.run([
                "kicad-cli", "pcb", "export", "glb", drc_target,
                "-o", glb_path,
            ], capture_output=True, timeout=60)
            if glb_result.returncode == 0:
                complete_step(f"R{rnd} 3D Export", {"glb": "pipeline-board.glb"})
            else:
                complete_step(f"R{rnd} 3D Export", {"error": "GLB export failed"})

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
        elif rnd > 0 and rnd - best_round >= 3:
            log(f"  No improvement for 3 rounds (best: R{best_round}={best_v})")
            break

        if v == 0:
            log("  CONVERGED!")
            break

        # 10. Extract feedback for next round — from both DRC and router results
        prev_weights = (feedback or {}).get("failed_net_weights", {})
        failed_net_weights = dict(prev_weights)

        # Gently boost weights for nets the router couldn't route
        for net_name in routing_result.get("failed_nets", []):
            w = failed_net_weights.get(net_name, 1.0)
            failed_net_weights[net_name] = min(w * 1.2, 3.0)  # 20% boost per round, cap at 3x

        # Also boost from DRC shorts and unconnected
        for vi in drc.get("violations", []):
            if vi.get("type") == "shorting_items":
                for item in vi.get("items", []):
                    desc = item.get("description", "")
                    # Extract net name from description like "... [NET_NAME] ..."
                    import re as _re
                    m = _re.search(r'\[([^\]]+)\]', desc)
                    if m and m.group(1) not in ("", "<no net>"):
                        net = m.group(1)
                        w = failed_net_weights.get(net, 1.0)
                        failed_net_weights[net] = min(w * 1.5, 10.0)

        feedback = {"failed_net_weights": failed_net_weights}
        boosted = sum(1 for w in failed_net_weights.values() if w > 1.0)
        log(f"  Feedback: {boosted} nets with boosted HPWL weight")

    # Final state
    state["status"] = "complete"
    state["best_violations"] = int(best_v)
    state["best_round"] = best_round
    (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

    progress["status"] = "done"
    progress["finished_at"] = time.time()
    progress_path.write_text(json.dumps(progress, indent=2))

    total_dt = time.time() - total_t0
    log(f"\n=== BEST: R{best_round} = {best_v} violations [{total_dt:.0f}s total] ===")


if __name__ == "__main__":
    main()

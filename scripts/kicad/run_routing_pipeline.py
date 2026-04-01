#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Run the routing pipeline from constraints.toml configuration.

Reads routing steps from hardware/constraints.toml and executes them
in sequence. Handles manifest, zone clearance fix, and 3D model injection.

Usage:
    python run_routing_pipeline.py [--skip-layout]
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import tomllib

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HARDWARE = os.path.join(ROOT, "hardware")
ROUTER = os.path.join(ROOT, ".tools", "KiCadRoutingTools")
UV = "uv run --with numpy --with scipy --with shapely python"


def load_config():
    toml_path = os.path.join(HARDWARE, "constraints.toml")
    with open(toml_path, "rb") as f:
        return tomllib.load(f)


def run(cmd, **kwargs):
    print(f"  $ {cmd[:120]}{'...' if len(cmd) > 120 else ''}")
    result = subprocess.run(cmd, shell=True, cwd=ROUTER, capture_output=True, text=True, **kwargs)
    if result.stdout:
        print(result.stdout, end='')
    if result.stderr:
        print(result.stderr, end='')
    return result.returncode, result.stdout or ''


def _parse_json_summary(output: str) -> dict:
    """Extract JSON_SUMMARY from routing output."""
    import json as _json
    for line in output.splitlines():
        if line.strip().startswith("JSON_SUMMARY:"):
            try:
                return _json.loads(line.strip()[len("JSON_SUMMARY:"):].strip())
            except _json.JSONDecodeError:
                pass
    return {}


def step_bga_fanout(step, defaults, pcb, fanout):
    args = [
        f'{UV} bga_fanout.py',
        f'"{pcb}" --output "{fanout}"',
        f'--component {step["component"]}',
        f'--layers {" ".join(step["layers"])}',
        f'--track-width {step.get("track_width", defaults.get("track_width", 0.1))}',
        f'--clearance {step.get("clearance", defaults.get("clearance", 0.075))}',
        f'--via-size {step.get("via_size", defaults.get("via_size", 0.2))}',
        f'--via-drill {step.get("via_drill", defaults.get("via_drill", 0.1))}',
    ]
    if step.get("diff_pairs"):
        args.append(f'--diff-pairs {" ".join(f"\"{p}\"" for p in step["diff_pairs"])}')
    if step.get("diff_pair_gap"):
        args.append(f'--diff-pair-gap {step["diff_pair_gap"]}')
    if step.get("primary_escape"):
        args.append(f'--primary-escape {step["primary_escape"]}')
    if step.get("rebalance_escape"):
        args.append("--rebalance-escape")
    if step.get("via_in_pad"):
        args.append("--via-in-pad")
    return run(" \\\n    ".join(args))


def step_route_planes(step, defaults, pcb):
    args = [
        f'{UV} route_planes.py',
        f'"{pcb}" --overwrite',
        f'--nets {" ".join(f"\"{n}\"" for n in step["nets"])}',
        f'--plane-layers {" ".join(step.get("plane_layers", []))}',
        f'--layers {" ".join(step.get("layers", defaults.get("layers", ["F.Cu", "B.Cu"])))}',
    ]
    if step.get("zone_clearance"):
        args.append(f'--zone-clearance {step["zone_clearance"]}')
    if step.get("board_edge_clearance"):
        args.append(f'--board-edge-clearance {step["board_edge_clearance"]}')
    return run(" \\\n    ".join(args))


def step_route_diff(step, defaults, pcb):
    d = defaults
    args = [
        f'{UV} route_diff.py',
        f'"{pcb}" --overwrite',
        f'--nets {" ".join(f"\"{n}\"" for n in step["nets"])}',
        f'--layers {" ".join(step.get("layers", d.get("layers", ["F.Cu", "B.Cu"])))}',
        f'--track-width {step.get("track_width", d.get("track_width", 0.2))}',
        f'--clearance {step.get("clearance", d.get("clearance", 0.15))}',
        f'--via-size {step.get("via_size", d.get("via_size", 0.45))}',
        f'--via-drill {step.get("via_drill", d.get("via_drill", 0.2))}',
        f'--diff-pair-gap {step.get("diff_pair_gap", d.get("diff_pair_gap", 0.15))}',
        f'--grid-step {step.get("grid_step", d.get("grid_step", 0.05))}',
        f'--max-ripup {step.get("max_ripup", d.get("max_ripup", 5))}',
        f'--max-iterations {step.get("max_iterations", d.get("max_iterations", 500000))}',
        f'--via-cost {step.get("via_cost", d.get("via_cost", 20))}',
        f'--routing-clearance-margin {step.get("routing_clearance_margin", d.get("routing_clearance_margin", 1.3))}',
        '--verbose',
    ]
    for ref in step.get("no_bga_zones", []):
        args.append(f'--no-bga-zones {ref}')
    if step.get("auto_pth_no_via_zones"):
        args.append("--auto-pth-no-via-zones")
    return run(" \\\n    ".join(args) + " || true")


def step_route(step, defaults, pcb_in, pcb_out, overwrite=False):
    d = defaults
    args = [
        f'{UV} route.py',
    ]
    if overwrite:
        args.append(f'"{pcb_in}" --overwrite')
    else:
        args.append(f'"{pcb_in}" "{pcb_out}"')
    # Pass net patterns if specified (otherwise --auto routes all unrouted)
    net_patterns = step.get("nets", ["*"])
    if net_patterns != ["*"]:
        args.append(f'--nets {" ".join(f"\"{n}\"" for n in net_patterns)}')
    args.extend([
        '--auto',
        f'--layers {" ".join(step.get("layers", d.get("layers", ["F.Cu", "B.Cu"])))}',
        f'--track-width {step.get("track_width", d.get("track_width", 0.2))}',
        f'--clearance {step.get("clearance", d.get("clearance", 0.15))}',
        f'--via-size {step.get("via_size", d.get("via_size", 0.45))}',
        f'--via-drill {step.get("via_drill", d.get("via_drill", 0.2))}',
        f'--via-cost {step.get("via_cost", d.get("via_cost", 20))}',
        f'--max-iterations {step.get("max_iterations", d.get("max_iterations", 500000))}',
        f'--max-ripup {step.get("max_ripup", d.get("max_ripup", 5))}',
        f'--grid-step {step.get("grid_step", d.get("grid_step", 0.05))}',
        f'--routing-clearance-margin {step.get("routing_clearance_margin", d.get("routing_clearance_margin", 1.3))}',
    ])
    for ref in step.get("no_bga_zones", []):
        args.append(f'--no-bga-zones {ref}')
    if step.get("layer_costs"):
        args.append(f'--layer-costs {" ".join(str(c) for c in step["layer_costs"])}')
    return run(" \\\n    ".join(args))


def fix_zone_clearance(pcb_paths, design_clearance=0.15):
    """Fix kipy zone clearance bug and strip stale fills."""
    print("\n=== Fix zone clearance ===")
    for pcb in pcb_paths:
        if not os.path.exists(pcb):
            continue
        with open(pcb) as f:
            lines = f.readlines()
        in_zone = False
        current_zone_net = ""
        clearance_fixed = 0
        out = []
        for line in lines:
            if line.strip().startswith("(zone"):
                in_zone = True
                current_zone_net = ""
            if in_zone and '(net "' in line:
                import re as _re
                m = _re.search(r'\(net "([^"]*)"', line)
                if m:
                    current_zone_net = m.group(1)
            if in_zone and "(polygon" in line:
                in_zone = False
            if in_zone and "(clearance 0)" in line:
                line = line.replace("(clearance 0)", f"(clearance {design_clearance})")
                clearance_fixed += 1
            # Fix thermal bridge width — kipy writes 0 which means no copper spoke
            if in_zone and "(thermal_bridge_width 0)" in line:
                line = line.replace("(thermal_bridge_width 0)", "(thermal_bridge_width 0.25)")
            # Power zones (+1V2, +2V5) need higher priority than GND on shared layers
            # so they claim their area instead of GND taking everything
            if in_zone and "(hatch edge" in line and current_zone_net in ("+1V2", "+2V5", "+3V3"):
                line = "\t\t(priority 1)\n" + line
            out.append(line)
        # Keep fills — DRC --refill-zones regenerates them internally with
        # the corrected clearance. Stripping fills causes 62+ power pads to
        # be unconnected because DRC doesn't write refilled zones back to disk.
        final = out
        fills_removed = 0
        with open(pcb, "w") as f:
            f.writelines(final)
        print(f"  {os.path.basename(pcb)}: {clearance_fixed} clearance fixes, {fills_removed} stale fills stripped")


def main():
    config = load_config()
    board = config.get("board", {})
    routing = config.get("routing", {})
    defaults = routing.get("defaults", {})
    steps = routing.get("steps", [])

    board_name = board.get("name", "board")
    pcb = os.path.join(HARDWARE, "kvm-carrier.kicad_pcb")
    pro = os.path.join(HARDWARE, "kvm-carrier.kicad_pro")
    fanout = os.path.join(HARDWARE, "kvm-carrier-fanout.kicad_pcb")
    routed = os.path.join(HARDWARE, "kvm-carrier-routed.kicad_pcb")

    # Setup
    for ext in ["-fanout.kicad_pro", "-routed.kicad_pro"]:
        dest = pcb.replace(".kicad_pcb", ext)
        subprocess.run(["cp", pro, dest])

    # Clear manifest
    manifest = os.path.join(HARDWARE, "routing_manifest.json")
    if os.path.exists(manifest):
        os.remove(manifest)

    # Install router if needed
    if not os.path.isdir(ROUTER):
        subprocess.run(["bash", os.path.join(ROOT, "scripts", "kicad", "install_router.sh")])

    # Progress reporter for dev server
    from pipeline_progress import PipelineProgress
    progress = PipelineProgress()  # Appends to layout progress

    def _render_step(pcb_file, step_name):
        """Render a snapshot after each routing step."""
        try:
            safe_name = step_name.lower().replace(' ', '-').replace('+', 'plus')
            render_name = f"step-{safe_name}.png"
            render_path = os.path.join(ROOT, "site", "public", "pcb", render_name)
            subprocess.run([
                "kicad-cli", "pcb", "render", pcb_file,
                "-o", render_path, "--width", "1600", "--height", "1200"
            ], timeout=30, capture_output=True)
            progress.render_available(render_name, step_name)
        except Exception:
            pass

    # Strip zone fills before routing — fills from previous runs block routing probes
    # (especially CSI stubs on In1.Cu buried under GND zone fill)
    for pcb_file in [fanout, routed]:
        if os.path.exists(pcb_file):
            with open(pcb_file) as f:
                lines = f.readlines()
            out = []
            skip = 0
            for line in lines:
                if skip > 0:
                    skip += line.count("(") - line.count(")")
                    continue
                if "(filled_polygon" in line:
                    skip = line.count("(") - line.count(")")
                    continue
                out.append(line)
            with open(pcb_file, "w") as f:
                f.writelines(out)

    print(f"=== {board_name} Routing Pipeline ({len(steps)} steps) ===\n")

    for i, step in enumerate(steps):
        name = step.get("name", f"Step {i+1}")
        tool = step["tool"]
        print(f"\n--- Step {i+1}: {name} ---")
        progress.start_step(name, tool)

        rc, stdout = 0, ''
        if tool == "bga_fanout":
            rc, stdout = step_bga_fanout(step, defaults, pcb, fanout)
        elif tool == "route_planes":
            rc, stdout = step_route_planes(step, defaults, fanout)
        elif tool == "route_diff":
            # Retry diff pair routing up to 3 times, keep best result
            import shutil
            best_rc, best_stdout, best_routed = None, '', 0
            backup = fanout + ".retry-backup"
            shutil.copy2(fanout, backup)

            for attempt in range(3):
                if attempt > 0:
                    shutil.copy2(backup, fanout)  # Restore clean state
                    print(f"  Retry {attempt+1}/3 for {name}...")

                rc, stdout = step_route_diff(step, defaults, fanout)
                summary = _parse_json_summary(stdout)
                routed_count = summary.get('successful', 0)

                if best_rc is None or routed_count > best_routed:
                    best_rc, best_stdout, best_routed = rc, stdout, routed_count
                    shutil.copy2(fanout, backup + ".best")

                if summary.get('failed', 0) == 0:
                    break  # All pairs routed

            # Restore best result
            if os.path.exists(backup + ".best"):
                shutil.copy2(backup + ".best", fanout)
                rc, stdout = best_rc, best_stdout
                os.remove(backup + ".best")
            if os.path.exists(backup):
                os.remove(backup)
        elif tool == "route":
            if i == len(steps) - 1 or steps[i+1]["tool"] != "route":
                is_first_route = not os.path.exists(routed)
                if is_first_route:
                    rc, stdout = step_route(step, defaults, fanout, routed)
                else:
                    rc, stdout = step_route(step, defaults, routed, routed, overwrite=True)
            else:
                rc, stdout = step_route(step, defaults, fanout, routed)

        # Extract stats from routing output
        summary = _parse_json_summary(stdout)
        step_details = {}
        if summary.get('successful') is not None:
            step_details['routed'] = summary.get('successful', 0)
            step_details['failed'] = summary.get('failed', 0)
        if summary.get('total_vias') is not None:
            step_details['vias'] = summary['total_vias']
        if summary.get('routed_diff_pairs'):
            step_details['pairs'] = ', '.join(summary['routed_diff_pairs'])

        if rc and rc != 0:
            progress.fail_step(name)
        else:
            progress.complete_step(name, step_details)

        # Render after each step
        _render_step(fanout if not os.path.exists(routed) else routed, name)

    # Add GND stitching vias and power plane via drops
    progress.start_step("Power vias", "postprocess")
    try:
        via_script = os.path.join(ROOT, "scripts", "kicad", "add_power_vias.py")
        for pcb in [fanout, routed]:
            if os.path.exists(pcb):
                subprocess.run(["python3", via_script, pcb], timeout=60, cwd=ROOT)
        progress.complete_step("Power vias")
    except Exception as e:
        progress.fail_step("Power vias", str(e))

    # Post-routing fixes
    progress.start_step("Zone clearance fix", "postprocess")
    fix_zone_clearance([fanout, routed], defaults.get("clearance", 0.15))
    progress.complete_step("Zone clearance fix")

    # Refill zones via pcbnew (kicad-cli can't write zone fills)
    progress.start_step("Zone refill", "postprocess")
    try:
        refill_script = os.path.join(ROOT, "scripts", "kicad", "refill_zones.py")
        for pcb in [fanout, routed]:
            if os.path.exists(pcb):
                subprocess.run(
                    ["uv", "run", refill_script, pcb],
                    timeout=120, cwd=ROOT
                )
        progress.complete_step("Zone refill")
    except Exception as e:
        print(f"  Zone refill failed: {e} (DRC will refill internally)")
        progress.fail_step("Zone refill", str(e))

    # Re-apply zone fixes after pcbnew refill (pcbnew drops priority and clearance)
    fix_zone_clearance([fanout, routed], defaults.get("clearance", 0.15))

    # DRC
    progress.start_step("DRC", "validation")
    try:
        import json as _json
        drc_json = os.path.join(ROOT, "site", "public", "pcb", "drc-results.json")
        subprocess.run([
            "kicad-cli", "pcb", "drc", routed,
            "--format", "json", "--refill-zones", "--output", drc_json
        ], timeout=120)
        if os.path.exists(drc_json):
            with open(drc_json) as f:
                drc = _json.load(f)
            shorts = sum(1 for v in drc.get('violations', []) if v.get('type') == 'shorting_items')
            unconnected = len(drc.get('unconnected_items', []))
            violations = len(drc.get('violations', []))
            progress.set_drc(shorts, unconnected, violations)
            progress.complete_step("DRC", {"shorts": shorts, "unconnected": unconnected})
        else:
            progress.fail_step("DRC", "DRC output not found")
    except Exception as e:
        progress.fail_step("DRC", str(e))

    # Adaptive GND stitching — place vias at DRC-reported GND disconnect points
    progress.start_step("Adaptive GND stitching", "postprocess")
    try:
        if os.path.exists(drc_json):
            sys.path.insert(0, os.path.join(ROOT, "scripts", "kicad"))
            sys.path.insert(0, os.path.join(ROOT, ".tools", "KiCadRoutingTools"))
            from kicad_parser import parse_kicad_pcb as _parse
            from add_power_vias import add_adaptive_gnd_stitching
            for pcb_file in [routed]:
                if os.path.exists(pcb_file):
                    _pcb = _parse(pcb_file)
                    with open(pcb_file) as _f:
                        _content = _f.read()
                    _content, _count = add_adaptive_gnd_stitching(_pcb, _content, drc_json)
                    if _count > 0:
                        with open(pcb_file, "w") as _f:
                            _f.write(_content)
            # Re-run DRC after adding vias (kicad-cli refills zones internally)
            subprocess.run([
                "kicad-cli", "pcb", "drc", routed,
                "--format", "json", "--refill-zones", "--output", drc_json
            ], timeout=120)
            if os.path.exists(drc_json):
                with open(drc_json) as f:
                    drc = _json.load(f)
                shorts = sum(1 for v in drc.get('violations', []) if v.get('type') == 'shorting_items')
                unconnected = len(drc.get('unconnected_items', []))
                progress.set_drc(shorts, unconnected, len(drc.get('violations', [])))
        progress.complete_step("Adaptive GND stitching")
    except Exception as e:
        print(f"  Adaptive GND stitching failed: {e}")
        progress.fail_step("Adaptive GND stitching", str(e))

    # 3D model injection + final render + GLB export
    progress.start_step("3D export", "render")
    try:
        subprocess.run(["python3", os.path.join(ROOT, "scripts", "kicad", "add_3d_models.py"), routed], timeout=30)
        pcb_dir = os.path.join(ROOT, "site", "public", "pcb")
        # Final render
        subprocess.run([
            "kicad-cli", "pcb", "render", routed,
            "-o", os.path.join(pcb_dir, "pipeline-render.png"), "--width", "2400", "--height", "1800"
        ], timeout=60)
        progress.render_available("pipeline-render.png")
        # GLB export
        subprocess.run([
            "kicad-cli", "pcb", "export", "glb", routed,
            "-o", os.path.join(pcb_dir, "pipeline-board.glb"),
            "--include-tracks", "--include-pads", "--include-zones",
            "--include-silkscreen", "--include-soldermask"
        ], timeout=120)
        progress.complete_step("3D export", {"glb": "pipeline-board.glb"})
    except Exception as e:
        progress.fail_step("3D export", str(e))

    # Connectivity validation
    progress.start_step("Connectivity check", "validation")
    try:
        import json as _json
        drc_path = os.path.join(ROOT, "site", "public", "pcb", "drc-results.json")
        if os.path.exists(drc_path):
            with open(drc_path) as f:
                drc = _json.load(f)
            shorts = sum(1 for v in drc.get('violations', []) if v.get('type') == 'shorting_items')
            unconnected = drc.get('unconnected_items', [])

            # Categorize unconnected
            from collections import Counter
            unconnected_nets = Counter()
            for item in unconnected:
                for i in item.get('items', []):
                    desc = i.get('description', '')
                    if '[' in desc:
                        net = desc.split('[')[1].split(']')[0]
                        unconnected_nets[net] += 1
                        break

            # Separate intentional vs real unconnected
            intentional = sum(c for n, c in unconnected_nets.items() if 'unconnected' in n.lower())
            real = len(unconnected) - intentional

            print(f"\n=== Connectivity Report ===")
            print(f"  Shorts: {shorts}")
            print(f"  Unconnected: {real} real + {intentional} intentional = {len(unconnected)} total")
            if unconnected_nets:
                print(f"  Top unconnected nets:")
                for net, count in unconnected_nets.most_common(10):
                    if 'unconnected' not in net.lower():
                        print(f"    {count:3d}x {net}")

            progress.complete_step("Connectivity check", {
                "shorts": shorts,
                "unconnected": real,
                "intentional": intentional,
            })

            if shorts > 0:
                print(f"\n  FAIL: {shorts} shorts — board has electrical conflicts")
            if real > 10:
                print(f"\n  WARNING: {real} unconnected items — significant routing failures")
            elif real > 0:
                print(f"\n  INFO: {real} unconnected items remaining")
            else:
                print(f"\n  PASS: all nets connected (0 shorts, 0 unconnected)")
        else:
            progress.fail_step("Connectivity check", "DRC results not found")
    except Exception as e:
        progress.fail_step("Connectivity check", str(e))

    progress.finish("done" if shorts == 0 else "failed")
    print(f"\n=== Done ===")
    print(f"Fanout: {fanout}")
    print(f"Routed: {routed}")
    print(f"Dev server: http://localhost:4321/dev")


if __name__ == "__main__":
    main()

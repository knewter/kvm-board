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


def extract_pad_positions(pcb_path: str) -> dict[str, list[list[float]]]:
    """Extract actual pad positions from embedded footprints in the PCB.

    Returns {net_name: [[x1,y1], [x2,y2], ...]} with global pad coordinates.
    This gives the router actual pin positions instead of component centers.
    """
    import re as _re
    import math as _math

    with open(pcb_path) as f:
        content = f.read()

    # Find footprints with positions and references
    footprints = []
    for m in _re.finditer(
        r'\(footprint\s+"[^"]*"[^\n]*\n\s+\(at\s+([\d.]+)\s+([\d.]+)(?:\s+([\d.]+))?\)', content
    ):
        fp_x, fp_y = float(m.group(1)), float(m.group(2))
        fp_rot = float(m.group(3) or 0)
        ref_m = _re.search(r'"Reference"\s+"([^"]+)"', content[m.start():m.start()+2000])
        if ref_m:
            footprints.append((ref_m.group(1), fp_x, fp_y, fp_rot, m.start()))

    # Extract pads per net
    from collections import defaultdict
    net_pads: dict[str, list[list[float]]] = defaultdict(list)

    for ref, fp_x, fp_y, fp_rot, start in footprints:
        block = content[start:start+10000]
        for pm in _re.finditer(r'\(pad\s+"([^"]+)"\s+\w+\s+\w+', block):
            after = block[pm.start():pm.start()+300]
            at_m = _re.search(r'\(at\s+([\d.-]+)\s+([\d.-]+)', after)
            net_m = _re.search(r'\(net\s+"([^"]+)"\)', after)
            if at_m and net_m:
                lx, ly = float(at_m.group(1)), float(at_m.group(2))
                net = net_m.group(1)
                rot_r = _math.radians(fp_rot)
                gx = fp_x + lx * _math.cos(rot_r) - ly * _math.sin(rot_r)
                gy = fp_y + lx * _math.sin(rot_r) + ly * _math.cos(rot_r)
                # Deduplicate (same position for same net)
                existing = net_pads[net]
                if not any(abs(p[0]-gx) < 0.01 and abs(p[1]-gy) < 0.01 for p in existing):
                    net_pads[net].append([round(gx, 4), round(gy, 4)])

    # Only return nets with 2+ pads (routable).
    # Exclude power/ground nets — they connect via zones, not traces.
    power_nets = {"GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5", "VBUS",
                  "V3_3", "V1_2", "V1_8", "V2_5", "V5", "AGND"}
    return {n: pts for n, pts in net_pads.items()
            if len(pts) >= 2 and n not in power_nets and len(pts) <= 20}


def add_cartouche_to_pcb(pcb_path: str, cfg) -> None:
    """Add title block / cartouche to the PCB silkscreen layer."""
    with open(pcb_path) as f:
        content = f.read()

    ox, oy = cfg.origin_x, cfg.origin_y
    bw, bh = cfg.width, cfg.height
    theme = cfg.theme

    # Cartouche in bottom-right corner
    cart_w = bw * 0.4
    cart_h = bh * 0.25
    x1 = ox + bw - cart_w - 1
    y1 = oy + bh - cart_h - 1
    x2 = ox + bw - 1
    y2 = oy + bh - 1

    items = []

    # Border rectangle (4 lines — gr_rect may have compatibility issues)
    for (lx1, ly1, lx2, ly2) in [(x1,y1,x2,y1), (x2,y1,x2,y2), (x2,y2,x1,y2), (x1,y2,x1,y1)]:
        items.append(f'  (gr_line (start {lx1:.4f} {ly1:.4f}) (end {lx2:.4f} {ly2:.4f}) '
                     f'(stroke (width 0.15) (type default)) (layer "F.SilkS"))')

    # Horizontal divider (splits cartouche into top title and bottom info)
    mid_y = y1 + cart_h * 0.5
    items.append(f'  (gr_line (start {x1:.4f} {mid_y:.4f}) (end {x2:.4f} {mid_y:.4f}) '
                 f'(stroke (width 0.1) (type default)) (layer "F.SilkS"))')

    # KiCad 10 requires (uuid ...) on gr_text items
    import hashlib
    def _uuid(seed: str) -> str:
        h = hashlib.sha256(seed.encode()).hexdigest()
        return f"{h[:8]}-{h[8:12]}-4{h[13:16]}-a{h[17:20]}-{h[20:32]}"

    def gr_text(text, x, y, size, bold=False, align="center", seed=""):
        uid = _uuid(f"cartouche-{seed}-{text}")
        bold_str = "\n\t\t\t\t(bold yes)" if bold else ""
        justify = f"\n\t\t\t(justify {align})" if align != "center" else ""
        return (f'\t(gr_text "{text}"\n'
                f'\t\t(at {x:.4f} {y:.4f} 0)\n'
                f'\t\t(layer "F.SilkS")\n'
                f'\t\t(uuid "{uid}")\n'
                f'\t\t(effects\n'
                f'\t\t\t(font\n'
                f'\t\t\t\t(size {size} {size})\n'
                f'\t\t\t\t(thickness {size*0.15:.2f}){bold_str}\n'
                f'\t\t\t){justify}\n'
                f'\t\t)\n'
                f'\t)')

    name = theme.get("name", "Board")
    name_x = (x1 + x2) / 2
    name_y = y1 + cart_h * 0.25
    items.append(gr_text(name, name_x, name_y, 3.0, bold=True, seed="name"))

    rev = theme.get("rev", "0.1")
    subtitle = theme.get("subtitle", "")
    url = theme.get("url", "")

    info_y = mid_y + cart_h * 0.15
    items.append(gr_text("REV", x1 + 5, info_y, 1.0, align="left", seed="rev_label"))
    items.append(gr_text(rev, x1 + 15, info_y, 1.5, align="left", seed="rev_value"))

    info_y2 = mid_y + cart_h * 0.35
    if subtitle:
        items.append(gr_text(subtitle, name_x, info_y2, 1.0, seed="subtitle"))

    info_y3 = mid_y + cart_h * 0.55
    if url:
        items.append(gr_text(url, x1 + 15, info_y3, 1.0, align="left", seed="url"))

    # Insert before closing paren
    item_text = "\n".join(items)
    last_paren = content.rfind(")")
    if last_paren >= 0:
        content = content[:last_paren] + "\n" + item_text + "\n)\n"

    with open(pcb_path, "w") as f:
        f.write(content)


def add_zones_to_pcb(pcb_path: str, cfg) -> None:
    """Add GND copper pour zones to the PCB for F.Cu, B.Cu, and In1.Cu."""
    import re as _re
    with open(pcb_path) as f:
        content = f.read()

    # Look up net numbers from the PCB's net declarations
    net_nums = {}
    for m in _re.finditer(r'^\s+\(net (\d+) "([^"]+)"\)', content, _re.MULTILINE):
        net_nums[m.group(2)] = int(m.group(1))
    gnd_net = net_nums.get("GND", 0)
    v33_net = net_nums.get("+3V3", 0)

    # Board outline in page coordinates
    ox, oy = cfg.origin_x, cfg.origin_y
    x1, y1 = ox, oy
    x2, y2 = ox + cfg.width, oy + cfg.height
    margin = 0.3  # zone edge clearance

    zones = []
    # GND pour on F.Cu and B.Cu (signal layers)
    for layer in ["F.Cu", "B.Cu"]:
        zones.append(f'''  (zone (net {gnd_net}) (net_name "GND") (layer "{layer}") (hatch edge 0.5)
    (connect_pads (clearance 0.15))
    (min_thickness 0.1)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.25))
    (polygon (pts
      (xy {x1+margin} {y1+margin}) (xy {x2-margin} {y1+margin})
      (xy {x2-margin} {y2-margin}) (xy {x1+margin} {y2-margin})
    ))
  )''')

    # GND plane on In1.Cu
    zones.append(f'''  (zone (net {gnd_net}) (net_name "GND") (layer "In1.Cu") (hatch edge 0.5)
    (connect_pads (clearance 0.15))
    (min_thickness 0.1)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.25))
    (polygon (pts
      (xy {x1+margin} {y1+margin}) (xy {x2-margin} {y1+margin})
      (xy {x2-margin} {y2-margin}) (xy {x1+margin} {y2-margin})
    ))
  )''')

    # +3V3 plane on In2.Cu
    zones.append(f'''  (zone (net {v33_net}) (net_name "+3V3") (layer "In2.Cu") (hatch edge 0.5)
    (priority 1)
    (connect_pads (clearance 0.15))
    (min_thickness 0.1)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.25))
    (polygon (pts
      (xy {x1+margin} {y1+margin}) (xy {x2-margin} {y1+margin})
      (xy {x2-margin} {y2-margin}) (xy {x1+margin} {y2-margin})
    ))
  )''')

    # Insert zones before the closing paren
    zone_text = "\n".join(zones)
    last_paren = content.rfind(")")
    if last_paren >= 0:
        content = content[:last_paren] + "\n" + zone_text + "\n)\n"

    with open(pcb_path, "w") as f:
        f.write(content)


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
    origin_offsets: dict[str, tuple[float, float]] | None = None,
) -> dict[str, tuple[float, float]]:
    """Run greedy legalization on placer output positions.

    Positions are in CENTER coordinates. Converts to top-left for
    PlacementState, accounting for origin offsets (pin headers have
    origin at pin 1, not at center).
    """
    from constraints import ManufacturingConstraint
    from placer.occupied import PlacementState
    from placer.legalize import legalize_greedy, legalize, LegalizationError

    mfg = ManufacturingConstraint()
    state = PlacementState(board_w, board_h, mfg)

    offsets = origin_offsets or {}

    # Register all components (convert center → top-left)
    # For components with origin != center, the top-left is:
    #   top_left = center - origin_offset - (size/2 - origin_offset)
    #            = center - size/2
    # Wait — center IS at origin + offset. So:
    #   origin = center - offset
    #   top_left = origin - (some padding) ≈ center - offset - pad
    # Actually the placer CENTER = geometric center of courtyard.
    # top_left = center - w/2, center - h/2 (regardless of origin offset).
    # The origin offset only matters for PCB export, not for legalization.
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

    # Edge connectors are fixed during legalization (snapped to board edges).
    # Module headers are NOT fixed — the placer decides their position
    # based on wirelength optimization + routing feedback.
    fixed_refs: set[str] = set()
    ref_to_idx_k = {r: i for i, r in enumerate(pi.kicad_refs)}
    for ec in pi.edge_constraints:
        kref = ec.get("ref", "")
        if kref in ref_to_idx_k:
            fixed_refs.add(pi.comp_refs[ref_to_idx_k[kref]])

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

        # 6b. Re-apply module pairing after legalization.
        # Use the first header's legalized position, place second header
        # at exactly +spacing in X, same Y. Clamp both to board bounds.
        ref_to_idx_k = {r: i for i, r in enumerate(pi.kicad_refs)}
        for mc in pi.module_constraints:
            headers = mc.get("headers", [])
            spacing = mc.get("spacing", 25.0)
            valid = [(h, pi.comp_refs[ref_to_idx_k[h]]) for h in headers if h in ref_to_idx_k]
            if len(valid) < 2:
                continue
            # Use first header's position as anchor
            _, first_ref = valid[0]
            fx, fy = positions[first_ref]
            # Ensure the pair fits on the board
            max_h = max(pi.comp_heights[pi.comp_refs.index(cr)] for _, cr in valid)
            fy = max(max_h / 2 + 2.0, min(fy, cfg.height - max_h / 2 - 2.0))
            total_w = spacing + pi.comp_widths[pi.comp_refs.index(valid[-1][1])]
            fx = max(pi.comp_widths[pi.comp_refs.index(first_ref)] / 2 + 2.0,
                     min(fx, cfg.width - total_w - 2.0))
            for i_h, (_, cr) in enumerate(valid):
                positions[cr] = (fx + i_h * spacing, fy)

        # 6c. Ensure module pairs don't overlap each other vertically.
        # Each module pair occupies a vertical band. If two pairs overlap,
        # push them apart so plugged-in module boards don't collide.
        module_bands = []  # (y_min, y_max, refs_list)
        for mc in pi.module_constraints:
            headers = mc.get("headers", [])
            valid = [(h, pi.comp_refs[ref_to_idx_k[h]]) for h in headers if h in ref_to_idx_k]
            if not valid:
                continue
            ys = [positions[cr][1] for _, cr in valid]
            heights = [pi.comp_heights[pi.comp_refs.index(cr)] for _, cr in valid]
            max_h = max(heights)
            y_center = sum(ys) / len(ys)
            module_bands.append((y_center - max_h / 2, y_center + max_h / 2,
                                 [cr for _, cr in valid], max_h))

        # Sort by Y center and push apart if overlapping
        module_bands.sort(key=lambda b: (b[0] + b[1]) / 2)
        for i in range(1, len(module_bands)):
            prev_bot = module_bands[i-1][1]
            curr_top = module_bands[i][0]
            gap = 3.0  # minimum gap between module bodies
            if curr_top < prev_bot + gap:
                # Push current module down
                shift = prev_bot + gap - curr_top
                for cr in module_bands[i][2]:
                    x, y = positions[cr]
                    positions[cr] = (x, y + shift / 2)
                # Also push previous module up
                for cr in module_bands[i-1][2]:
                    x, y = positions[cr]
                    positions[cr] = (x, y - shift / 2)
                # Update bands
                module_bands[i] = (module_bands[i][0] + shift/2, module_bands[i][1] + shift/2,
                                   module_bands[i][2], module_bands[i][3])
                module_bands[i-1] = (module_bands[i-1][0] - shift/2, module_bands[i-1][1] - shift/2,
                                     module_bands[i-1][2], module_bands[i-1][3])

        # 6d. Push components out of cartouche exclusion zone
        cart_w = cfg.width * 0.4
        cart_h = cfg.height * 0.25
        cart_x1 = cfg.width - cart_w - 1
        cart_y1 = cfg.height - cart_h - 1
        for ref, (cx, cy) in list(positions.items()):
            w = comp_widths.get(ref, 1.0)
            h = comp_heights.get(ref, 1.0)
            # Check if component overlaps cartouche zone
            if (cx + w/2 > cart_x1 and cx - w/2 < cfg.width - 1 and
                cy + h/2 > cart_y1 and cy - h/2 < cfg.height - 1):
                # Push left or up — whichever is smaller displacement
                dx_left = cx + w/2 - cart_x1
                dy_up = cy + h/2 - cart_y1
                if dx_left < dy_up:
                    positions[ref] = (cx - dx_left - 1.0, cy)
                else:
                    positions[ref] = (cx, cy - dy_up - 1.0)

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

        # Add copper pour zones + cartouche
        add_zones_to_pcb(pcb_path, cfg)
        add_cartouche_to_pcb(pcb_path, cfg)

        # Extract actual pad positions from embedded footprints for the router
        pad_positions = extract_pad_positions(pcb_path)
        pad_pos_path = f"/tmp/{board_name}-pad-positions.json"
        with open(pad_pos_path, "w") as f:
            json.dump(pad_positions, f)
        log(f"[{time.time()-t0:.1f}s] PCB exported ({len(pad_positions)} nets with pad positions)")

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
                 "--positions", pcb_path, "--multilayer", "--grid-step", "0.1",
                 "--pad-positions", pad_pos_path],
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

        # Renders on first and last rounds
        if is_last_round or rnd == 0:
            # 2D copper plot (thumbnail — shows traces red=F.Cu, blue=B.Cu)
            copper_name = f"round-{rnd}-copper.png"
            pdf_path = str(state_dir / f"round-{rnd}-copper.pdf")
            copper_png = str(state_dir / copper_name)
            subprocess.run([
                "kicad-cli", "pcb", "export", "pdf", drc_target,
                "-o", pdf_path, "--layers", "F.Cu,B.Cu,F.SilkS,Edge.Cuts",
            ], capture_output=True, timeout=30)
            subprocess.run(["pdftoppm", "-png", "-r", "300", "-singlefile",
                            pdf_path, copper_png.replace(".png", "")],
                           capture_output=True, timeout=15)
            if Path(copper_png).exists():
                emit_render(copper_name, f"R{rnd} copper")

            # 3D render (main board view — shows last, displayed as primary)
            render_name2 = f"round-{rnd}-routed.png"
            subprocess.run([
                "kicad-cli", "pcb", "render", drc_target,
                "-o", str(state_dir / render_name2), "--width", "1600", "--height", "1200",
            ], capture_output=True, timeout=30)
            emit_render(render_name2, f"R{rnd} board")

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

        # 10. Extract feedback for next round.
        # ONLY boost nets that the router couldn't route — these are the nets
        # whose components need to be closer together. Don't boost from DRC
        # shorts (those are trace quality issues, not placement issues).
        # Reset weights each round — no accumulation.
        failed_net_weights: dict[str, float] = {}
        for net_name in routing_result.get("failed_nets", []):
            failed_net_weights[net_name] = 3.0  # 3x weight for failed nets

        feedback = {"failed_net_weights": failed_net_weights}
        log(f"  Feedback: {len(failed_net_weights)} failed nets boosted 3x")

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

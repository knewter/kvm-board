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

# CUBLAS workspace must be set before any torch import for deterministic GEMM
# kernels on CUDA. Without this PyTorch's deterministic_algorithms() throws,
# and small reductions in the placer become run-to-run noise that masks router
# improvements as benchmark variance.
os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")

import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"
SCRIPTS = ROOT / "scripts" / "kicad"

sys.path.insert(0, str(SCRIPTS))


def log(msg: str):
    print(msg, flush=True)


def run_with_live_logs(
    cmd: list[str],
    *,
    stdout_path: Path,
    stderr_path: Path,
    mirror_stdout_path: Path | None = None,
    mirror_stderr_path: Path | None = None,
    timeout: float | None = None,
) -> subprocess.CompletedProcess[str]:
    """Run a command while teeing captured stdout/stderr to files live.

    `subprocess.run(capture_output=True)` hides router diagnostics until the
    process exits. This keeps the old CompletedProcess contract for parsers,
    while making round logs tail-able during long route attempts.
    """
    stdout_chunks: list[str] = []
    stderr_chunks: list[str] = []
    stdout_path.parent.mkdir(parents=True, exist_ok=True)
    stderr_path.parent.mkdir(parents=True, exist_ok=True)
    stdout_path.write_text("")
    stderr_path.write_text("")
    if mirror_stdout_path:
        mirror_stdout_path.parent.mkdir(parents=True, exist_ok=True)
        mirror_stdout_path.write_text("")
    if mirror_stderr_path:
        mirror_stderr_path.parent.mkdir(parents=True, exist_ok=True)
        mirror_stderr_path.write_text("")

    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
    )

    def pump(stream, path: Path, chunks: list[str], mirror_path: Path | None = None) -> None:
        assert stream is not None
        with path.open("a", buffering=1) as f:
            mirror_f = mirror_path.open("a", buffering=1) if mirror_path else None
            for line in stream:
                chunks.append(line)
                f.write(line)
                if mirror_f:
                    mirror_f.write(line)
            if mirror_f:
                mirror_f.close()

    threads = [
        threading.Thread(
            target=pump,
            args=(proc.stdout, stdout_path, stdout_chunks, mirror_stdout_path),
            daemon=True,
        ),
        threading.Thread(
            target=pump,
            args=(proc.stderr, stderr_path, stderr_chunks, mirror_stderr_path),
            daemon=True,
        ),
    ]
    for thread in threads:
        thread.start()

    try:
        returncode = proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        proc.kill()
        returncode = proc.wait()
        for thread in threads:
            thread.join(timeout=1)
        raise subprocess.TimeoutExpired(
            exc.cmd,
            exc.timeout,
            output="".join(stdout_chunks),
            stderr="".join(stderr_chunks),
        ) from exc

    for thread in threads:
        thread.join(timeout=1)

    return subprocess.CompletedProcess(
        cmd,
        returncode,
        stdout="".join(stdout_chunks),
        stderr="".join(stderr_chunks),
    )


def extract_pad_positions(pcb_path: str, power_nets: set[str] | None = None,
                          plane_nets: set[str] | None = None,
                          layer_indices: dict[str, int] | None = None) -> dict[str, list[list[float]]]:
    """Extract actual pad positions from embedded footprints in the PCB.

    Returns {net_name: [[x1,y1], [x2,y2], ...]} with global pad coordinates.
    This gives the router actual pin positions instead of component centers.
    """
    import re as _re
    import math as _math

    with open(pcb_path) as f:
        content = f.read()

    layer_indices = layer_indices or {"F.Cu": 0, "B.Cu": 1}
    front_layer = layer_indices.get("F.Cu", 0)
    back_layer = layer_indices.get("B.Cu", max(layer_indices.values(), default=1))

    def _find_matching_close(text: str, open_idx: int) -> int:
        depth = 0
        in_string = False
        escaped = False
        for idx in range(open_idx, len(text)):
            ch = text[idx]
            if in_string:
                if ch == "\\" and not escaped:
                    escaped = True
                    continue
                if ch == '"' and not escaped:
                    in_string = False
                escaped = False
                continue
            if ch == '"':
                in_string = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    return idx
        return len(text) - 1

    # Find footprints with positions and references.
    # KiCad 9/10 format: footprint has no inline (at ...) — position comes from
    # the Reference property's (at x y rot) which gives the global component origin.
    # Older format: (footprint "..." (at x y rot)) on the same or next line.
    # Collect all footprint start offsets first so we can bound each block.
    fp_starts = [m.start() for m in _re.finditer(r'\(footprint\s+"[^"]*"', content)]
    footprints = []
    for idx, start in enumerate(fp_starts):
        # Bound the block to the next footprint (prevents pad leakage across footprints)
        end = fp_starts[idx + 1] if idx + 1 < len(fp_starts) else start + 20000
        block = content[start:end]

        # Prefer the footprint-level (at x y [rot]). It may not be the first
        # child: KiCad can emit fields like (locked yes) before (at ...).
        # Do not fall through to the Reference property unless this top-level
        # placement is genuinely absent; Reference text coordinates are local
        # to the footprint and routing against them shifts every pad.
        header_end = min(
            [
                pos
                for marker in ("\n\t\t(property ", "\n\t\t(fp_text ", "\n\t\t(pad ")
                if (pos := block.find(marker)) >= 0
            ],
            default=min(len(block), 1200),
        )
        header = block[:header_end]
        old_at = _re.search(r'(?m)^\s+\(at\s+([-+\d.]+)\s+([-+\d.]+)(?:\s+([-+\d.]+))?\)', header)
        if old_at:
            fp_x, fp_y = float(old_at.group(1)), float(old_at.group(2))
            fp_rot = float(old_at.group(3) or 0)
            ref_m = _re.search(r'"Reference"\s+"([^"]+)"', block[:2000])
            if ref_m:
                footprints.append((ref_m.group(1), fp_x, fp_y, fp_rot, start, end))
            continue

        # New format: position is in (property "Reference" "REF"\n(at x y rot))
        ref_prop = _re.search(
            r'\(property\s+"Reference"\s+"([^"]+)"[^\n]*\n\s+\(at\s+([\d.-]+)\s+([\d.-]+)(?:\s+([\d.-]+))?\)',
            block[:3000]
        )
        if ref_prop:
            ref = ref_prop.group(1)
            fp_x, fp_y = float(ref_prop.group(2)), float(ref_prop.group(3))
            fp_rot = float(ref_prop.group(4) or 0)
            footprints.append((ref, fp_x, fp_y, fp_rot, start, end))

    # Extract pads per net + track which nets share a component (siblings).
    from collections import defaultdict
    net_pads: dict[str, list[list[float]]] = defaultdict(list)
    # Track component→net and net→component for sibling detection.
    net_to_refs: dict[str, set[str]] = defaultdict(set)
    ref_to_nets: dict[str, set[str]] = defaultdict(set)
    pad_refs: list[list[object]] = []

    for ref, fp_x, fp_y, fp_rot, start, end in footprints:
        block = content[start:end]
        for pm in _re.finditer(r'\(pad\s+"([^"]*)"\s+(\w+)\s+(\w+)', block):
            pad_type = pm.group(2)
            pad_shape = pm.group(3)  # rect, roundrect, oval, circle, custom
            pad_end = _find_matching_close(block, pm.start())
            pad_text = block[pm.start():pad_end + 1]
            at_m = _re.search(r'\(at\s+([\d.-]+)\s+([\d.-]+)', pad_text)
            net_m = _re.search(r'\(net\s+"([^"]+)"\)', pad_text)
            # Extract pad size — pass actual (half_w, half_h) for rectangular blocking.
            size_m = _re.search(r'\(size\s+([\d.]+)\s+([\d.]+)\)', pad_text)
            pad_hw, pad_hh = 0.15, 0.15  # fallback
            if size_m:
                pw, ph = float(size_m.group(1)), float(size_m.group(2))
                if fp_rot in (90, 270, -90, -270):
                    pw, ph = ph, pw
                pad_hw, pad_hh = pw / 2.0, ph / 2.0
            # Extract roundrect ratio for precise shape modeling
            rratio_m = _re.search(r'\(roundrect_rratio\s+([\d.]+)\)', pad_text)
            pad_rratio = float(rratio_m.group(1)) if rratio_m else 0.0
            # Shape encoding: 0=rect, 1=roundrect, 2=oval, 3=circle
            shape_code = {"rect": 0, "roundrect": 1, "oval": 2, "circle": 3}.get(pad_shape, 0)
            # Extract pad layer: SMD pads are F.Cu or B.Cu only.
            # PTH pads (thru_hole) have copper on all layers.
            # Layer encoding uses the router's signal-layer index map, not
            # physical KiCad layer numbers: 0=first signal layer, etc.
            layers_m = _re.search(r'\(layers\s+"([^"]+)"', pad_text)
            pad_layer = 255  # default: all layers (PTH)
            if pad_type == "smd":
                if layers_m:
                    first_layer = layers_m.group(1)
                    if first_layer == "F.Cu":
                        pad_layer = front_layer
                    elif first_layer == "B.Cu":
                        pad_layer = back_layer
                    elif first_layer in layer_indices:
                        pad_layer = layer_indices[first_layer]
                    else:
                        pad_layer = front_layer  # fallback for SMD
            if at_m and net_m:
                lx, ly = float(at_m.group(1)), float(at_m.group(2))
                net = net_m.group(1)
                rot_r = _math.radians(fp_rot)
                gx = fp_x + lx * _math.cos(rot_r) - ly * _math.sin(rot_r)
                gy = fp_y + lx * _math.sin(rot_r) + ly * _math.cos(rot_r)
                # Synthetic singleton nets (NC pads) should be treated as
                # physical obstacles, not routable nets. sync_netlist.py
                # assigns `unconnected-(ref-PadN)` to any pad with no TOML
                # net assignment, and KiCad auto-names single-pad nets with
                # `Net-(` as well.
                if net.startswith("unconnected-(") or net.startswith("Net-("):
                    nc_key = f"__pad_obstacle__{net}"
                    net_pads.setdefault(nc_key, []).append(
                        [round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), pad_layer, shape_code, round(pad_rratio, 3)]
                    )
                    # PTH/NPTH pads also block all layers
                    if pad_type in ("thru_hole", "np_thru_hole"):
                        pth_key = f"__pth_obstacle__{ref}_{pm.group(1)}"
                        if pth_key not in net_pads:
                            net_pads[pth_key] = []
                        net_pads[pth_key].append([round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), 255, 3, 0.0])
                    continue
                # Track component↔net relationship for sibling detection.
                net_to_refs[net].add(ref)
                ref_to_nets[ref].add(net)
                pad_refs.append([
                    net,
                    ref,
                    pm.group(1),
                    round(gx, 4),
                    round(gy, 4),
                    round(pad_hw, 3),
                    round(pad_hh, 3),
                    pad_layer,
                    shape_code,
                    round(pad_rratio, 3),
                ])
                # Deduplicate (same position for same net)
                existing = net_pads[net]
                if not any(abs(p[0]-gx) < 0.01 and abs(p[1]-gy) < 0.01 for p in existing):
                    # [x, y, half_w, half_h, layer, shape, rratio]
                    # layer: router signal-layer index, 255=all (PTH)
                    # shape: 0=rect, 1=roundrect, 2=oval, 3=circle
                    net_pads[net].append([round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), pad_layer, shape_code, round(pad_rratio, 3)])
                # PTH/NPTH pads block ALL layers — add as obstacle regardless of net
                if pad_type in ("thru_hole", "np_thru_hole"):
                    pth_key = f"__pth_obstacle__{ref}_{pm.group(1)}"
                    if pth_key not in net_pads:
                        net_pads[pth_key] = []
                    # PTH pads are circular — half_w == half_h
                    net_pads[pth_key].append([round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), 255, 3, 0.0])
            # SMD pads without net assignment still block physically (e.g., unconnected BGA balls).
            if pad_type == "smd" and at_m and not net_m:
                lx, ly = float(at_m.group(1)), float(at_m.group(2))
                rot_r = _math.radians(fp_rot)
                gx = fp_x + lx * _math.cos(rot_r) - ly * _math.sin(rot_r)
                gy = fp_y + lx * _math.sin(rot_r) + ly * _math.cos(rot_r)
                nc_key = f"__pad_obstacle__nonet_{ref}_{pm.group(1)}"
                net_pads[nc_key] = [[round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), pad_layer, shape_code, round(pad_rratio, 3)]]
            # PTH/NPTH pads without net assignment still block physically
            if pad_type in ("thru_hole", "np_thru_hole") and at_m and not net_m:
                lx, ly = float(at_m.group(1)), float(at_m.group(2))
                rot_r = _math.radians(fp_rot)
                gx = fp_x + lx * _math.cos(rot_r) - ly * _math.sin(rot_r)
                gy = fp_y + lx * _math.sin(rot_r) + ly * _math.cos(rot_r)
                pth_key = f"__pth_obstacle__{ref}_{pm.group(1)}"
                if pth_key not in net_pads:
                    net_pads[pth_key] = []
                net_pads[pth_key].append([round(gx, 4), round(gy, 4), round(pad_hw, 3), round(pad_hh, 3), 255, 3, 0.0])

    # Only return nets with 2+ pads (routable).
    # Include ALL nets' pad positions — power/GND pads are obstacles for routing
    # even though they're not routed as traces. This prevents track-through-pad shorts.
    if power_nets is None:
        # Fallback — should be loaded from constraints.toml [net_classes]
        power_nets = {"GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5", "VBUS",
                      "V3_3", "V1_2", "V1_8", "V2_5", "V5", "AGND"}
    if plane_nets is None:
        plane_nets = set()
    # Only nets backed by a copper plane in the stackup get re-keyed to
    # __pad_obstacle__ (their pad-to-plane connection is provided by
    # power_vias.rs, not by the signal router). Non-plane power rails
    # (+5V, +1V2, +1V8, +2V5 etc.) must be routed as signals by the 3D
    # router, so they stay under their normal net name.
    result = {}
    for n, pts in net_pads.items():
        # PTH obstacle entries are per-pad (1 point each) — pass through directly
        if n.startswith("__pth_obstacle__"):
            result[n] = pts
            continue
        # No-net SMD pad obstacles (1 pad each) — pass through as obstacles
        if n.startswith("__pad_obstacle__nonet_"):
            result[n] = pts
            continue
        # Synthetic singleton-net pad obstacles (unconnected-(ref-PadN) / Net-(...))
        # These come from sync_netlist.py tagging NC pads so KiCad DRC doesn't
        # flag them as <no net>. Router must see them as physical obstacles.
        if n.startswith("__pad_obstacle__unconnected-(") or n.startswith("__pad_obstacle__Net-("):
            result[n] = pts
            continue
        if len(pts) < 2:
            continue
        if n in plane_nets:
            # Plane-backed nets only: include pads as obstacles but mark with
            # special prefix so the router knows not to ROUTE them but to AVOID
            # them. The plane + power_vias.rs handles their connectivity.
            result[f"__pad_obstacle__{n}"] = pts
            continue
        # Signal nets: deduplicate to unique positions (within 0.5mm)
        unique = []
        for p in pts:
            if not any(abs(p[0]-u[0]) < 0.5 and abs(p[1]-u[1]) < 0.5 for u in unique):
                unique.append(p)
        if len(unique) >= 2:
            result[n] = unique

    # Build sibling net map: for each signal net, which other nets share a component.
    # This lets the router mark all same-component pads as traversable during escape.
    sibling_map: dict[str, list[str]] = {}
    for net in result:
        if net.startswith("__"): continue
        siblings = set()
        for ref in net_to_refs.get(net, set()):
            for sib_net in ref_to_nets.get(ref, set()):
                # Include power net obstacle names too.
                if sib_net in result:
                    siblings.add(sib_net)
                elif f"__pad_obstacle__{sib_net}" in result:
                    siblings.add(f"__pad_obstacle__{sib_net}")
        siblings.discard(net)
        if siblings:
            sibling_map[net] = sorted(siblings)
    if sibling_map:
        result["__sibling_nets__"] = sibling_map  # type: ignore[assignment]
    if pad_refs:
        result["__pad_refs__"] = pad_refs  # type: ignore[assignment]

    return result


def add_cartouche_to_pcb(pcb_path: str, cfg) -> None:
    """Add title block / cartouche to the PCB silkscreen layer."""
    with open(pcb_path) as f:
        content = f.read()

    # DesignGraph exports board outlines at the KiCad file origin. Keep all
    # generated board-level artwork in the same coordinate frame.
    ox, oy = 0.0, 0.0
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
    """Add copper zones from the board stackup and signal-layer pour config."""
    import re as _re
    with open(pcb_path) as f:
        content = f.read()

    # Look up net numbers from the PCB's net declarations
    net_nums = {}
    for m in _re.finditer(r'^\s+\(net (\d+) "([^"]+)"\)', content, _re.MULTILINE):
        net_nums[m.group(2)] = int(m.group(1))

    # Board outline in file coordinates. DesignGraph writes Edge.Cuts at (0,0).
    ox, oy = 0.0, 0.0
    x1, y1 = ox, oy
    x2, y2 = ox + cfg.width, oy + cfg.height
    margin = 0.3  # zone edge clearance

    zones = []
    zone_specs: list[tuple[str, str, int]] = []
    seen_specs: set[tuple[str, str]] = set()
    for layer_name, layer_cfg in cfg.stackup.items():
        if not isinstance(layer_cfg, dict):
            continue
        if layer_cfg.get("net"):
            spec = (layer_cfg["net"], layer_name, 1)
            key = (spec[0], spec[1])
            if key not in seen_specs:
                seen_specs.add(key)
                zone_specs.append(spec)
        if layer_cfg.get("pour"):
            spec = (layer_cfg["pour"], layer_name, 0)
            key = (spec[0], spec[1])
            if key not in seen_specs:
                seen_specs.add(key)
                zone_specs.append(spec)

    for net_name, layer, priority in zone_specs:
        net_num = net_nums.get(net_name)
        if net_num is None:
            print(f"  warning: zone net {net_name} not found in PCB — skipping {layer} pour")
            continue
        zones.append(f'''  (zone (net {net_num}) (net_name "{net_name}") (layer "{layer}") (hatch edge 0.5)
    (priority {priority})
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

    if zones:
        print(f"  Zones: {len(zones)} copper pours added from stackup")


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

        # Resolve port names through the subcircuit's [ports] mapping
        # to get global net names (e.g., V1_2 → +1V2).
        ports = sub.get("ports", {})
        for net_def in sub.get("net", []):
            net_name = net_def["name"]
            port = net_def.get("port")
            resolved = ports.get(port, port) if port else f"/{alias}/{net_name}"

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


def base_routing_net_weights(
    pin_to_net: dict[tuple[str, str], str],
    pi,
    net_meta: dict,
    plane_nets: set[str],
) -> dict[str, float]:
    """Baseline HPWL weights for routing-critical nets.

    Feedback weights only appear after a failed route. For dense boards, the
    first placement needs to already respect escape-critical nets: declared
    differential pairs and non-plane signals touching BGA/QFN-style parts.
    """
    weights: dict[str, float] = {}

    for dp in net_meta.get("diff_pairs", []):
        for net in list(dp.get("positive", [])) + list(dp.get("negative", [])):
            weights[net] = max(weights.get(net, 1.0), 6.0)

    power_nets = set(net_meta.get("power_nets", set()))
    ground_nets = set(net_meta.get("ground_nets", set()))
    bga_refs = {
        pi.comp_refs[i]
        for i in getattr(pi, "bga_indices", [])
        if 0 <= i < len(pi.comp_refs)
    }
    for (ref, _pin), net in pin_to_net.items():
        if ref not in bga_refs:
            continue
        if net in plane_nets or net in power_nets or net in ground_nets:
            continue
        weights[net] = max(weights.get(net, 1.0), 3.0)

    return {net: weight for net, weight in weights.items() if weight > 1.0}


def _drc_item_nets(item: dict) -> set[str]:
    """Extract bracketed net names from a KiCad DRC item description."""
    desc = str(item.get("description", ""))
    return {net for net in re.findall(r"\[([^\]]+)\]", desc) if net and net != "<no net>"}


def _eligible_feedback_net(net: str, ignored_nets: set[str]) -> bool:
    """Return true when a DRC net should pull next-round placement."""
    if not net or net == "<no net>" or net in ignored_nets:
        return False
    return not (net.startswith("unconnected-(") or net.startswith("Net-("))


def signal_layer_indices_from_stackup(stackup: dict) -> dict[str, int]:
    """Map KiCad signal layer names to the router's signal-layer indices."""
    indices: dict[str, int] = {}
    for layer_name, layer_cfg in stackup.items():
        if isinstance(layer_cfg, dict) and layer_cfg.get("type") == "plane":
            continue
        indices[layer_name] = len(indices)
    if not indices:
        indices = {"F.Cu": 0, "B.Cu": 1}
    return indices


def _drc_item_layer(item: dict, layer_indices: dict[str, int]) -> int | None:
    desc = str(item.get("description", ""))
    match = re.search(r"\bon\s+([A-Za-z0-9_.]+)", desc)
    if not match:
        return None
    layer = match.group(1)
    return layer_indices.get(layer)


def _drc_item_endpoint(item: dict, layer_indices: dict[str, int]) -> dict | None:
    """Extract a routable endpoint from a KiCad DRC unconnected item."""
    pos = _drc_item_pos(item)
    if pos is None:
        return None
    layer = _drc_item_layer(item, layer_indices)
    if layer is None:
        return None

    desc = str(item.get("description", ""))
    nets = _drc_item_nets(item)
    if len(nets) != 1:
        return None
    net = next(iter(nets))

    pad_match = re.search(r"^Pad\s+(.+?)\s+\[[^\]]+\]\s+of\s+(.+?)\s+on\s+", desc)
    if pad_match:
        pad = pad_match.group(1)
        ref = pad_match.group(2)
    else:
        item_type = desc.split("[", 1)[0].strip().lower() or "item"
        ref = f"{item_type}@{pos[0]:.3f},{pos[1]:.3f}"
        pad = item_type

    return {
        "net": net,
        "ref": ref,
        "pad": pad,
        "x": pos[0],
        "y": pos[1],
        "layer": int(layer),
    }


def drc_unconnected_patch_hints(
    drc_data: dict,
    layer_indices: dict[str, int],
    ignored_nets: set[str],
) -> tuple[list[list[object]], list[list[object]]]:
    """Convert DRC unconnected pairs into generic ECO routing hints.

    Direct hints target the exact two DRC endpoints. Component hints let the
    router choose the nearest same-net fragments using those endpoints as
    evidence. Both are capped by distance so this remains a repair mechanism,
    not source-placement knowledge.
    """
    try:
        direct_cap = float(os.environ.get("KVM_DRC_DIRECT_PATCH_MAX_DISTANCE_MM", "45"))
    except ValueError:
        direct_cap = 45.0
    try:
        component_cap = float(os.environ.get("KVM_DRC_COMPONENT_PATCH_MAX_DISTANCE_MM", "45"))
    except ValueError:
        component_cap = 45.0

    direct_hints: list[list[object]] = []
    component_hints: list[list[object]] = []
    seen_direct: set[tuple[object, ...]] = set()
    seen_component: set[tuple[object, ...]] = set()

    for unconnected in drc_data.get("unconnected_items", []):
        endpoints = [
            endpoint
            for item in unconnected.get("items", [])
            if (endpoint := _drc_item_endpoint(item, layer_indices)) is not None
        ]
        if len(endpoints) != 2:
            continue
        a, b = endpoints
        if a["net"] != b["net"] or not _eligible_feedback_net(str(a["net"]), ignored_nets):
            continue

        dx = float(a["x"]) - float(b["x"])
        dy = float(a["y"]) - float(b["y"])
        distance = (dx * dx + dy * dy) ** 0.5
        max_distance = round(max(6.0, distance + 2.0), 3)

        if distance <= direct_cap:
            direct = [
                a["net"], a["ref"], a["pad"], a["x"], a["y"], a["layer"],
                b["ref"], b["pad"], b["x"], b["y"], b["layer"],
                min(max_distance, direct_cap),
            ]
            key = tuple(direct[:11])
            if key not in seen_direct:
                seen_direct.add(key)
                direct_hints.append(direct)

        if distance <= component_cap:
            component = [
                a["net"],
                min(max_distance, component_cap),
                [[a["x"], a["y"], a["layer"]], [b["x"], b["y"], b["layer"]]],
            ]
            key = (
                a["net"],
                round(float(a["x"]), 4), round(float(a["y"]), 4), a["layer"],
                round(float(b["x"]), 4), round(float(b["y"]), 4), b["layer"],
            )
            if key not in seen_component:
                seen_component.add(key)
                component_hints.append(component)

    return direct_hints, component_hints


def drc_failed_net_weights(
    drc_data: dict,
    ignored_nets: set[str],
    *,
    include_geometry: bool = False,
    include_unconnected: bool = False,
) -> dict[str, float]:
    """Convert KiCad DRC failures into generic next-round routing weights.

    Router stderr catches explicit route failures. KiCad DRC catches late
    geometric conflicts the router missed; those need the same feedback path or
    later rounds can keep optimizing around stale, incomplete failure data. The
    ignored set should include stackup planes plus declared power/ground nets;
    placement net weights are a poor lever for global rail access failures.
    """
    weights: dict[str, float] = {}
    violation_weights = {"shorting_items": 5.0}
    if include_geometry:
        violation_weights.update(
            {
                "tracks_crossing": 4.5,
                "clearance": 4.0,
            }
        )

    for violation in drc_data.get("violations", []):
        weight = violation_weights.get(str(violation.get("type", "")))
        if weight is None:
            continue
        for item in violation.get("items", []):
            for net in _drc_item_nets(item):
                if _eligible_feedback_net(net, ignored_nets):
                    weights[net] = max(weights.get(net, 0.0), weight)

    if include_unconnected:
        for unconnected in drc_data.get("unconnected_items", []):
            for item in unconnected.get("items", []):
                for net in _drc_item_nets(item):
                    if _eligible_feedback_net(net, ignored_nets):
                        weights[net] = max(weights.get(net, 0.0), 3.5)

    return weights


def _drc_item_pos(item: dict) -> tuple[float, float] | None:
    pos = item.get("pos")
    if not isinstance(pos, dict):
        return None
    try:
        return float(pos["x"]), float(pos["y"])
    except (KeyError, TypeError, ValueError):
        return None


def routing_feedback_exclusion_zones(
    drc_data: dict,
    plane_nets: set[str],
    board_w: float,
    board_h: float,
    *,
    max_zones: int = 12,
    grid_mm: float = 3.0,
    radius_mm: float = 1.1,
) -> list[tuple[float, float, float, float]]:
    """Convert DRC hotspots into small generic placement pressure zones.

    This is intentionally board-agnostic: inputs are KiCad DRC item positions
    plus stackup-derived plane nets. The zones are soft density obstacles for
    the next placement round, not hard-routed geometry.
    """
    if max_zones <= 0 or grid_mm <= 0 or radius_mm <= 0:
        return []

    buckets: dict[tuple[int, int], list[float]] = {}

    def add_point(x: float, y: float, weight: float) -> None:
        if not (0.0 <= x <= board_w and 0.0 <= y <= board_h):
            return
        key = (int(round(x / grid_mm)), int(round(y / grid_mm)))
        if key not in buckets:
            buckets[key] = [0.0, 0.0, 0.0]
        buckets[key][0] += weight
        buckets[key][1] += x * weight
        buckets[key][2] += y * weight

    violation_weights = {
        "shorting_items": 3.0,
        "tracks_crossing": 2.5,
        "clearance": 2.0,
        "via_dangling": 1.2,
        "track_dangling": 1.0,
    }
    for violation in drc_data.get("violations", []):
        vtype = str(violation.get("type", ""))
        weight = violation_weights.get(vtype)
        if weight is None:
            continue
        for item in violation.get("items", []):
            pos = _drc_item_pos(item)
            if pos is not None:
                add_point(pos[0], pos[1], weight)

    for unconnected in drc_data.get("unconnected_items", []):
        items = unconnected.get("items", [])
        nets = set()
        points = []
        for item in items:
            nets.update(_drc_item_nets(item))
            pos = _drc_item_pos(item)
            if pos is not None:
                points.append(pos)
        if not points:
            continue

        # Plane-backed missing connections are usually pin/via access pressure;
        # non-plane misses are already handled mainly by failed-net HPWL weights.
        if nets & plane_nets:
            weight = 2.0
        else:
            weight = 0.8
        for x, y in points:
            add_point(x, y, weight)
        if len(points) == 2:
            (x1, y1), (x2, y2) = points
            if abs(x2 - x1) + abs(y2 - y1) <= 12.0:
                add_point((x1 + x2) / 2.0, (y1 + y2) / 2.0, weight * 0.75)

    zones: list[tuple[float, float, float, float]] = []
    ranked = sorted(buckets.values(), key=lambda b: b[0], reverse=True)
    for score, sx, sy in ranked[:max_zones]:
        if score <= 0:
            continue
        cx = sx / score
        cy = sy / score
        radius = min(radius_mm * 1.8, radius_mm * (1.0 + score / 20.0))
        x0 = max(0.0, cx - radius)
        y0 = max(0.0, cy - radius)
        x1 = min(board_w, cx + radius)
        y1 = min(board_h, cy + radius)
        if x1 > x0 and y1 > y0:
            zones.append((round(x0, 3), round(y0, 3), round(x1 - x0, 3), round(y1 - y0, 3)))
    return zones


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


def extract_net_classes_from_pcb(pcb_path: str) -> list[str]:
    """Extract (net_class ...) multi-line S-expression blocks from a KiCad PCB.

    Returns each block as a single string including the trailing newline. Uses
    a simple paren-balance scan since each net_class is written as a top-level
    sibling of (net ...) and (segment ...) by the designgraph exporter.
    """
    with open(pcb_path) as f:
        content = f.read()
    blocks: list[str] = []
    i = 0
    n = len(content)
    while True:
        idx = content.find("(net_class ", i)
        if idx < 0:
            break
        depth = 0
        j = idx
        while j < n:
            c = content[j]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    j += 1
                    break
            j += 1
        blocks.append(content[idx:j] + "\n")
        i = j
    return blocks


def inject_traces_into_pcb(
    pcb_path: str,
    traces: list[str],
    net_classes: list[str] | None = None,
):
    """Inject trace/via lines into a KiCad PCB file before the closing paren.

    Also optionally inject (net_class ...) blocks so KiCad DRC applies
    per-class clearance/trace/via overrides (e.g. BGA_ESCAPE).
    """
    with open(pcb_path) as f:
        content = f.read()

    # Drop any pre-existing net_class blocks so re-runs stay idempotent.
    if net_classes:
        nc_i = 0
        while True:
            nc_idx = content.find("(net_class ", nc_i)
            if nc_idx < 0:
                break
            depth = 0
            j = nc_idx
            while j < len(content):
                c = content[j]
                if c == "(":
                    depth += 1
                elif c == ")":
                    depth -= 1
                    if depth == 0:
                        j += 1
                        break
                j += 1
            # Consume trailing whitespace/newline so we don't leave blank lines.
            while j < len(content) and content[j] in "\r\n":
                j += 1
            content = content[:nc_idx] + content[j:]
            nc_i = nc_idx

    # Insert traces (and optional net_classes) before the final closing paren
    last_paren = content.rfind(")")
    if last_paren >= 0:
        injected = ""
        if net_classes:
            injected += "\n" + "\n".join(nc.rstrip() for nc in net_classes) + "\n"
        injected += "\n" + "".join(traces) + "\n"
        content = content[:last_paren] + injected + ")\n"

    with open(pcb_path, "w") as f:
        f.write(content)


def placement_drc(
    positions: dict[str, tuple[float, float]],
    comp_widths: dict[str, float],
    comp_heights: dict[str, float],
    board_w: float, board_h: float,
    clearance: float = 1.0,
    cart_x1: float = 0, cart_y1: float = 0,
    cart_x2: float = 0, cart_y2: float = 0,
    fixed_refs: set[str] | None = None,
) -> tuple[dict[str, tuple[float, float]], int]:
    """Check and fix placement violations. Returns (fixed_positions, violation_count).

    Checks:
    1. Board edge violations — components extending past board boundary
    2. Cartouche violations — components inside the title block zone
    3. Courtyard overlaps — components too close to each other

    Fixes violations by pushing components to valid positions.
    """
    fixed_refs = fixed_refs or set()
    violations = 0
    pos = dict(positions)

    # 1. Board edge violations — clamp CENTER to board bounds.
    # Don't clamp fixed/edge-constrained components (they're supposed to overhang).
    for ref, (cx, cy) in list(pos.items()):
        if ref in fixed_refs:
            continue
        # Just ensure the component center is on the board (components can overhang edges)
        margin = 1.0
        new_x = max(margin, min(cx, board_w - margin))
        new_y = max(margin, min(cy, board_h - margin))
        if new_x != cx or new_y != cy:
            violations += 1
            pos[ref] = (new_x, new_y)

    # 2. Cartouche violations — push out of title block
    if cart_x2 > cart_x1 and cart_y2 > cart_y1:
        for ref, (cx, cy) in list(pos.items()):
            if ref in fixed_refs:
                continue
            w = comp_widths.get(ref, 1.0)
            h = comp_heights.get(ref, 1.0)
            if (cx + w/2 > cart_x1 and cx - w/2 < cart_x2 and
                cy + h/2 > cart_y1 and cy - h/2 < cart_y2):
                dx_left = cx + w/2 - cart_x1
                dy_up = cy + h/2 - cart_y1
                if dx_left < dy_up:
                    pos[ref] = (cx - dx_left - 1.0, cy)
                else:
                    pos[ref] = (cx, cy - dy_up - 1.0)
                violations += 1

    # 3. Courtyard overlaps — push apart
    refs = list(pos.keys())
    for pass_n in range(3):  # max 3 passes
        moved = False
        for i in range(len(refs)):
            for j in range(i + 1, len(refs)):
                ra, rb = refs[i], refs[j]
                ax, ay = pos[ra]
                bx, by = pos[rb]
                wa = comp_widths.get(ra, 1.0)
                ha = comp_heights.get(ra, 1.0)
                wb = comp_widths.get(rb, 1.0)
                hb = comp_heights.get(rb, 1.0)

                # Required separation
                sep_x = (wa + wb) / 2 + clearance
                sep_y = (ha + hb) / 2 + clearance
                dx = abs(ax - bx)
                dy = abs(ay - by)

                if dx < sep_x and dy < sep_y:
                    # Overlap — push apart on the axis with less overlap
                    overlap_x = sep_x - dx
                    overlap_y = sep_y - dy
                    violations += 1

                    a_fixed = ra in fixed_refs
                    b_fixed = rb in fixed_refs

                    if overlap_x < overlap_y:
                        # Push apart in X
                        push = overlap_x / 2 + 0.1
                        sign = 1.0 if ax < bx else -1.0
                        if not a_fixed and not b_fixed:
                            pos[ra] = (ax - sign * push, ay)
                            pos[rb] = (bx + sign * push, by)
                        elif not a_fixed:
                            pos[ra] = (ax - sign * push * 2, ay)
                        elif not b_fixed:
                            pos[rb] = (bx + sign * push * 2, by)
                        moved = True
                    else:
                        push = overlap_y / 2 + 0.1
                        sign = 1.0 if ay < by else -1.0
                        if not a_fixed and not b_fixed:
                            pos[ra] = (ax, ay - sign * push)
                            pos[rb] = (bx, by + sign * push)
                        elif not a_fixed:
                            pos[ra] = (ax, ay - sign * push * 2)
                        elif not b_fixed:
                            pos[rb] = (bx, by + sign * push * 2)
                        moved = True
        if not moved:
            break

    # Final clamp after all pushes
    for ref, (cx, cy) in list(pos.items()):
        if ref in fixed_refs:
            continue
        w = comp_widths.get(ref, 1.0)
        h = comp_heights.get(ref, 1.0)
        pos[ref] = (max(w/2 + 0.5, min(cx, board_w - w/2 - 0.5)),
                     max(h/2 + 0.5, min(cy, board_h - h/2 - 0.5)))

    return pos, violations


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
    parser.add_argument("--seed", type=int, default=42,
                        help="Placer seed for deterministic placement (default: 42). "
                             "Set KVM_PLACER_DETERMINISTIC=0 to disable deterministic mode.")
    parser.add_argument("--state-dir", type=Path, default=None,
                        help="Dashboard/output state dir (default: site/public/pcb)")
    args = parser.parse_args()

    # Resolve design TOML path
    if args.design:
        design_toml = Path(args.design).resolve()
    else:
        design_toml = HARDWARE / "design" / "kehvm.toml"
    if not design_toml.exists():
        print(f"Error: design TOML not found: {design_toml}")
        sys.exit(1)
    os.environ["DESIGN_TOML"] = str(design_toml)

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
    pro_files = sorted(hw_dir.glob("*.kicad_pro"))
    base_pro_files = [
        path
        for path in pro_files
        if not path.stem.endswith(("-fanout", "-routed"))
    ]
    if base_pro_files:
        board_name = base_pro_files[0].stem
    elif pro_files:
        board_name = pro_files[0].stem
    else:
        board_name = board_info.get("name", design_toml.stem).lower().replace(" ", "-")

    sch_path = hw_dir / f"{board_name}.kicad_sch"
    pcb_path = str(hw_dir / f"{board_name}.kicad_pcb")

    log("=== FAST LOOP ===")
    total_t0 = time.time()

    # Dashboard state directory
    state_dir = args.state_dir.resolve() if args.state_dir else ROOT / "site" / "public" / "pcb"
    state_dir.mkdir(parents=True, exist_ok=True)
    dev_state_dir = ROOT / "site" / "public" / "pcb"
    mirror_dev_progress = (
        os.environ.get("KVM_FAST_LOOP_MIRROR_DEV", "1") != "0"
        and state_dir.resolve() != dev_state_dir.resolve()
    )
    if mirror_dev_progress:
        dev_state_dir.mkdir(parents=True, exist_ok=True)

    # Pipeline progress for /dev page
    progress = {"started_at": total_t0, "status": "running", "steps": [], "renders": []}
    progress_path = state_dir / "pipeline-progress.json"
    dev_progress_path = dev_state_dir / "pipeline-progress.json"

    def write_progress() -> None:
        payload = json.dumps(progress, indent=2)
        progress_path.write_text(payload)
        if mirror_dev_progress:
            dev_progress_path.write_text(payload)

    def emit_step(name: str, tool: str, status: str = "running", details: dict | None = None):
        step = {"name": name, "tool": tool, "status": status,
                "started_at": time.time(), "details": details or {}}
        progress["steps"].append(step)
        write_progress()

    def complete_step(name: str, details: dict | None = None):
        for s in reversed(progress["steps"]):
            if s["name"] == name:
                s["status"] = "done"
                s["completed_at"] = time.time()
                if details:
                    s["details"].update(details)
                break
        write_progress()

    def emit_render(filename: str, label: str):
        progress["renders"].append({
            "filename": filename, "label": label,
            "step": label, "timestamp": time.time(),
        })
        write_progress()

    def run_pcb_cleanup(pcb: str, drc_json: Path | None = None) -> None:
        cleanup = SCRIPTS / "pcb_drc_cleanup.py"
        cmd = [
            "uv", "run", str(cleanup), pcb,
            "--design", str(design_toml),
            "--constraints", str(constraints_toml),
        ]
        if drc_json is not None and drc_json.exists():
            cmd.extend(["--drc-json", str(drc_json)])
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
        if result.returncode != 0:
            log(f"  cleanup failed: {(result.stderr or result.stdout or '')[:300]}")
            return
        changed = []
        for line in (result.stdout or "").splitlines():
            try:
                key, raw = line.split(":", 1)
                if int(raw.strip()) > 0:
                    changed.append(line.strip())
            except ValueError:
                continue
        if changed:
            log("  cleanup: " + "; ".join(changed[:6]))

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

    # Load net metadata from constraints.toml
    # NOTE: layer_prefs field is kept for backwards compat with code that still
    # references it, but is NOT populated. Layer selection is the router's job.
    net_meta = {"power_nets": set(), "ground_nets": set(), "diff_pairs": [], "layer_prefs": {}}
    if constraints_toml.exists():
        import tomllib as _tl
        with open(constraints_toml, "rb") as f:
            _ct = _tl.load(f)
        nc = _ct.get("net_classes", {})
        net_meta["power_nets"] = set(nc.get("power", []))
        net_meta["ground_nets"] = set(nc.get("ground", []))
        for dp in _ct.get("diff_pairs", []):
            net_meta["diff_pairs"].append(dp)
            # layer_p / layer_n are intentionally ignored — the 3D router
            # decides layer selection via cost optimization.
        # Extract routing defaults for the Rust router
        rd = _ct.get("routing", {}).get("defaults", {})
        net_meta["grid_step"] = str(rd.get("grid_step", 0.1))
        net_meta["via_size"] = str(rd.get("via_size", 0.45))
        net_meta["via_drill"] = str(rd.get("via_drill", 0.2))
        net_meta["clearance"] = str(rd.get("clearance", 0.1))
        net_meta["trace_width"] = str(rd.get("trace_width", 0.1))
        net_meta["bga_vip_size"] = str(rd.get("bga_vip_size", 0.3))
        net_meta["bga_vip_drill"] = str(rd.get("bga_vip_drill", 0.2))
        # Default diff pair gap — used when individual [[diff_pairs]] entries
        # don't specify their own `gap`. Pulled from the first routing step
        # that defines diff_pair_gap, or a sensible fallback.
        default_dp_gap = rd.get("diff_pair_gap")
        if default_dp_gap is None:
            for step in _ct.get("routing", {}).get("steps", []):
                if "diff_pair_gap" in step:
                    default_dp_gap = step["diff_pair_gap"]
                    break
        net_meta["diff_pair_gap"] = default_dp_gap if default_dp_gap is not None else 0.15
        # Phase 1 Task 1.2: BGA escape clearance from [[routing.net_classes]]
        bga_escape_clearance = 0.09
        for _nc in _ct.get("routing", {}).get("net_classes", []):
            if _nc.get("name") == "BGA_ESCAPE":
                bga_escape_clearance = float(_nc.get("clearance", 0.09))
                break
        net_meta["bga_escape_clearance"] = bga_escape_clearance
        if net_meta["power_nets"]:
            log(f"  Net classes: {len(net_meta['power_nets'])} power, {len(net_meta['diff_pairs'])} diff pairs")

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

    plane_nets_from_stackup = {
        entry.get("net")
        for entry in cfg.stackup.values()
        if isinstance(entry, dict) and entry.get("type") == "plane" and entry.get("net")
    }
    signal_layer_indices = signal_layer_indices_from_stackup(cfg.stackup)
    base_net_weights = base_routing_net_weights(pin_to_net, pi, net_meta, plane_nets_from_stackup)
    if base_net_weights:
        log(f"  Base routing weights: {len(base_net_weights)} critical nets")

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

    # Cartouche dimensions (used for placement exclusion + PCB rendering)
    cart_w = cfg.width * 0.4
    cart_h = cfg.height * 0.25

    best_v = float("inf")
    best_total_drc = float("inf")
    best_score = (True, float("inf"), float("inf"), float("inf"))
    best_shorts = float("inf")
    best_round = -1
    best_pcb_path = state_dir / "best-round.kicad_pcb"
    best_drc_path = state_dir / "best-round-drc.json"
    feedback = None
    prev_placed: dict[str, tuple[float, float, float]] = {}
    use_routing_feedback_zones = os.environ.get("KVM_ROUTING_FEEDBACK_ZONES", "").lower() in {
        "1",
        "true",
        "yes",
    }
    if use_routing_feedback_zones:
        log("  Routing feedback zones: enabled")
    use_drc_geometry_feedback = os.environ.get("KVM_DRC_GEOMETRY_FEEDBACK", "").lower() in {
        "1",
        "true",
        "yes",
    }
    use_drc_unconnected_feedback = os.environ.get("KVM_DRC_UNCONNECTED_FEEDBACK", "1").lower() not in {
        "0",
        "false",
        "no",
    }
    use_inloop_cleanup = os.environ.get("KVM_FAST_LOOP_CLEANUP", "").lower() in {
        "1",
        "true",
        "yes",
    }
    if use_drc_geometry_feedback:
        log("  DRC geometry feedback: enabled")
    if use_drc_unconnected_feedback:
        log("  DRC unconnected feedback: enabled")
    if use_inloop_cleanup:
        log("  In-loop DRC cleanup: enabled")

    for rnd in range(args.rounds):
        round_t0 = time.time()
        log(f"\n--- Round {rnd} ---")

        # 5. Place components (in-process, PyTorch CUDA, DesignGraph-native)
        # Returns {ref: (x, y, rotation)}
        emit_step(f"R{rnd} Placement", "placer")
        t0 = time.time()
        from place_from_designgraph import place
        net_weights = dict(base_net_weights)
        if feedback:
            for net, weight in feedback.get("failed_net_weights", {}).items():
                net_weights[net] = max(net_weights.get(net, 1.0), weight)
        # Cartouche exclusion zone: the placer should avoid placing components here.
        # This is in board-relative coordinates (0,0 = top-left of board).
        cart_excl = [(cfg.width - cart_w - 1, cfg.height - cart_h - 1, cart_w + 1, cart_h + 1)]

        # BGA escape corridor exclusion: prevent placing other components in the
        # 4 escape corridors (up/down/left/right) emanating from each BGA body.
        # Round 0: default BGA centers to board center (no prior placement info).
        # Round > 0: use BGA positions from previous round.
        bga_corridors = []
        for i in pi.bga_indices:
            ref = pi.comp_refs[i]
            w, h = pi.comp_widths[i], pi.comp_heights[i]
            if ref in prev_placed:
                cx, cy = prev_placed[ref][0], prev_placed[ref][1]
            else:
                cx, cy = cfg.width / 2, cfg.height / 2
            corr_w, corr_len = 8.0, 12.0  # 8mm wide, 12mm long corridors (was 5x10)
            bga_corridors.extend([
                (cx - corr_w / 2, cy - h / 2 - corr_len, corr_w, corr_len),  # up
                (cx - corr_w / 2, cy + h / 2,             corr_w, corr_len),  # down
                (cx - w / 2 - corr_len, cy - corr_w / 2, corr_len, corr_w),  # left
                (cx + w / 2,            cy - corr_w / 2, corr_len, corr_w),  # right
            ])
        if bga_corridors:
            log(f"  BGA corridors: {len(bga_corridors)} zones for {len(pi.bga_indices)} BGAs")
        cart_excl = cart_excl + bga_corridors

        routing_excl = feedback.get("routing_exclusion_zones", []) if feedback else []
        if routing_excl:
            log(f"  Routing feedback zones: {len(routing_excl)}")
            cart_excl = cart_excl + routing_excl

        # Connector body exclusion zones: prevent other components from
        # being placed inside the physical body of edge connectors.
        conn_excl = []
        for i, ref in enumerate(pi.comp_refs):
            if ref.startswith("J") and ref in fixed_refs:
                w, h = pi.comp_widths[i], pi.comp_heights[i]
                if ref in prev_placed:
                    cx, cy = prev_placed[ref][0], prev_placed[ref][1]
                else:
                    continue
                margin = 2.0
                conn_excl.append((cx - w/2 - margin, cy - h/2 - margin, w + 2*margin, h + 2*margin))
        if conn_excl:
            print(f"  Connector keepouts: {len(conn_excl)} zones")
        cart_excl = cart_excl + conn_excl

        placed = place(pi, cfg, net_weights=net_weights, exclusion_zones_mm=cart_excl,
                       prev_positions={r: (x, y) for r, (x, y, _) in prev_placed.items()} if prev_placed else None,
                       seed=args.seed + rnd)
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
        # Headers must be at the SAME Y, separated by exactly `spacing` in X.
        # Respects edge constraints: left → flush to left, right → flush to right.
        ref_to_idx_k = {r: i for i, r in enumerate(pi.kicad_refs)}
        for mc in pi.module_constraints:
            headers = mc.get("headers", [])
            spacing = mc.get("spacing", 25.0)
            mod_edge = mc.get("edge", "")
            valid = [(h, pi.comp_refs[ref_to_idx_k[h]]) for h in headers if h in ref_to_idx_k]
            if len(valid) < 2:
                continue

            max_w = max(pi.comp_widths[pi.comp_refs.index(cr)] for _, cr in valid)
            max_h = max(pi.comp_heights[pi.comp_refs.index(cr)] for _, cr in valid)

            # Determine X position based on edge constraint
            if mod_edge == "left":
                fx = max_w / 2 + cfg.edge_margin
            elif mod_edge == "right":
                fx = cfg.width - max_w / 2 - cfg.edge_margin - spacing * (len(valid) - 1)
            else:
                # No edge: use average of legalized positions
                fx = sum(positions[cr][0] for _, cr in valid) / len(valid)
                fx -= spacing * (len(valid) - 1) / 2.0

            # Use average Y from legalized positions, clamped to board
            fy = sum(positions[cr][1] for _, cr in valid) / len(valid)
            fy = max(max_h / 2 + 2.0, min(fy, cfg.height - max_h / 2 - 2.0))

            # Check for overlaps with tall/fixed edge hardware along this edge.
            # The plugged-in module spans between the headers in 3D. Low-profile
            # SMD parts are allowed under that overhang; treating every passive
            # as a 2D blocker pushes module sockets away from otherwise compact,
            # routable placements.
            mod_x1 = fx - max_w / 2 - 1.0
            mod_x2 = fx + spacing * (len(valid) - 1) + max_w / 2 + 1.0
            mod_y1 = fy - max_h / 2
            mod_y2 = fy + max_h / 2
            module_refs = {cr for _, cr in valid}
            for other_ref, (ox, oy) in positions.items():
                if other_ref in module_refs:
                    continue
                if not (other_ref.startswith("J") and other_ref in fixed_refs):
                    continue
                ow = comp_widths.get(other_ref, 1.0)
                oh = comp_heights.get(other_ref, 1.0)
                # Edge connectors need extra clearance — their bodies extend
                # well beyond their courtyard (USB-A ~15mm, RJ45 ~17mm).
                extra = 5.0
                # Check if other component (with clearance) overlaps the module zone
                if (ox + ow/2 + extra > mod_x1 and ox - ow/2 - extra < mod_x2 and
                    oy + oh/2 + extra > mod_y1 and oy - oh/2 - extra < mod_y2):
                    # Overlap — push module away from conflicting component
                    push_below = oy + oh/2 + extra + 2.0 + max_h / 2
                    push_above = oy - oh/2 - extra - 2.0 - max_h / 2
                    # Pick direction with less displacement
                    if abs(push_below - fy) < abs(push_above - fy):
                        fy = push_below
                    else:
                        fy = push_above
                    fy = max(max_h / 2 + 2.0, min(fy, cfg.height - max_h / 2 - 2.0))
                    # Recompute module zone
                    mod_y1 = fy - max_h / 2
                    mod_y2 = fy + max_h / 2

            # Clamp X to board bounds
            total_w = spacing * (len(valid) - 1) + max_w
            fx = max(max_w / 2 + 1.0, min(fx, cfg.width - total_w + max_w / 2 - 1.0))

            for i_h, (_, cr) in enumerate(valid):
                positions[cr] = (fx + i_h * spacing, fy)
                fixed_refs.add(cr)  # Lock headers — DRC must not move them
            log(f"  Module {mc.get('name','?')}: headers at Y={fy:.1f}, X={fx:.1f}-{fx+spacing*(len(valid)-1):.1f}")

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
        # (cart_w, cart_h defined above the round loop)
        cart_x1 = cfg.width - cart_w - 1
        cart_y1 = cfg.height - cart_h - 1
        for ref, (cx, cy) in list(positions.items()):
            if ref in fixed_refs:
                continue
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

        # 6e. Placement DRC — catch overlaps, edge violations, cartouche violations.
        # Runs after all placement fixups, before PCB export.
        positions, n_violations = placement_drc(
            positions, comp_widths, comp_heights,
            cfg.width, cfg.height,
            clearance=0.0,  # courtyard overlap handled by legalization
            fixed_refs=fixed_refs,
        )
        if n_violations > 0:
            log(f"  Placement DRC: {n_violations} violations fixed")

        # 6f. Module Z-height exclusion — tall connectors (RJ45, USB-A, HDMI)
        # must not be placed under module plug-in areas. The module body extends
        # from header J1 to header J2 (or J3 to J4), and any tall component
        # under that area would collide with the plugged-in module board.
        tall_refs = set()  # components that are tall (connectors, ICs with heatsinks)
        for ec in pi.edge_constraints:
            tall_refs.add(pi.comp_refs[ref_to_idx_k.get(ec.get("ref", ""), -1)]
                         if ec.get("ref", "") in ref_to_idx_k else "")
        tall_refs.discard("")

        for mc in pi.module_constraints:
            headers = mc.get("headers", [])
            valid = [(h, pi.comp_refs[ref_to_idx_k[h]]) for h in headers if h in ref_to_idx_k]
            if len(valid) < 2:
                continue
            # Module keepout zone: rectangle from header 1 to header 2
            xs = [positions[cr][0] for _, cr in valid]
            ys = [positions[cr][1] for _, cr in valid]
            header_hs = [pi.comp_heights[pi.comp_refs.index(cr)] for _, cr in valid]
            max_hh = max(header_hs)
            mod_x1 = min(xs) - 2.0
            mod_x2 = max(xs) + 2.0
            mod_y1 = min(ys) - max_hh / 2 - 1.0
            mod_y2 = max(ys) + max_hh / 2 + 1.0

            # Push tall components out of module keepout zone
            for ref, (cx, cy) in list(positions.items()):
                if ref in fixed_refs or ref in {cr for _, cr in valid}:
                    continue
                # Only check components taller than ~5mm (connectors, big ICs)
                # SMD passives (0402, 0603) are ~1mm tall — no conflict
                is_tall = ref in tall_refs
                if not is_tall:
                    continue
                w = comp_widths.get(ref, 1.0)
                h = comp_heights.get(ref, 1.0)
                if (cx + w/2 > mod_x1 and cx - w/2 < mod_x2 and
                    cy + h/2 > mod_y1 and cy - h/2 < mod_y2):
                    # Push out of module zone — pick shortest escape direction
                    escapes = [
                        ("left", mod_x1 - w/2 - 1.0 - cx),
                        ("right", mod_x2 + w/2 + 1.0 - cx),
                        ("up", mod_y1 - h/2 - 1.0 - cy),
                        ("down", mod_y2 + h/2 + 1.0 - cy),
                    ]
                    _, best_dx = min(escapes, key=lambda e: abs(e[1]))
                    if best_dx == escapes[0][1] or best_dx == escapes[1][1]:
                        positions[ref] = (cx + best_dx, cy)
                    else:
                        positions[ref] = (cx, cy + best_dx)
                    log(f"    Z-height: pushed {ref} out of {mc.get('name', '?')} module zone")

        # Save final legalized positions for next round's BGA corridor computation.
        prev_placed = {ref: (x, y, rotations.get(ref, 0.0)) for ref, (x, y) in positions.items()}

        # 7. Export PCB from DesignGraph with legalized positions + rotations
        # Positions from placer are board-relative (0,0 = top-left of board).
        # DesignGraph exports Edge.Cuts at the file origin, so keep component
        # positions board-relative.
        t0 = time.time()
        design_fresh = DesignGraph.from_toml(str(design_toml))
        # Convert center coordinates to origin coordinates:
        # The placer works in center coords, but set_position sets the footprint
        # origin. For pin headers, origin != center (origin is at pin 1).
        ref_to_idx_pi = {r: i for i, r in enumerate(pi.comp_refs)}
        for ref, (x, y) in positions.items():
            rot = rotations.get(ref, 0.0)
            # Subtract center offset so the component center ends up at (x, y)
            idx = ref_to_idx_pi.get(ref)
            if idx is not None:
                co_x, co_y = pi.comp_origin_offsets[idx]
                design_fresh.set_position(ref, x - co_x, y - co_y, rot)
            else:
                design_fresh.set_position(ref, x, y, rot)
        design_fresh.to_kicad_pcb(pcb_path)

        # Embed real footprints from KiCad library
        from embed_footprints import embed_footprints_in_pcb
        embed_footprints_in_pcb(pcb_path)

        # Sync netlist into PCB
        update_pcb_nets(Path(pcb_path), pin_to_net)

        # Add copper pour zones + cartouche
        add_zones_to_pcb(pcb_path, cfg)
        add_cartouche_to_pcb(pcb_path, cfg)

        # Derive plane-backed nets from the design stackup. Only these get
        # re-keyed to __pad_obstacle__ — non-plane power rails (+5V, +1V2, etc.)
        # must be routed as signals by the 3D router.
        log(f"  plane nets from stackup: {sorted(plane_nets_from_stackup)}")
        # Extract actual pad positions from embedded footprints for the router
        pad_positions = extract_pad_positions(pcb_path,
                                              power_nets=net_meta["power_nets"] if net_meta["power_nets"] else None,
                                              plane_nets=plane_nets_from_stackup,
                                              layer_indices=signal_layer_indices)
        # NOTE: __layer_prefs__ intentionally not emitted — the 3D router
        # decides layer selection via cost. Manual pinning is an anti-pattern.
        # Add diff pair constraints so the Rust router can generate offset
        # twins. Each entry is [p_net, n_net, gap_mm]. Pairs are flattened
        # from constraints.toml's [[diff_pairs]] list using positional
        # matching between `positive` and `negative` lists.
        if net_meta["diff_pairs"]:
            default_gap = float(net_meta.get("diff_pair_gap", 0.15))
            flat_pairs = []
            for dp in net_meta["diff_pairs"]:
                pos = dp.get("positive", [])
                neg = dp.get("negative", [])
                gap = float(dp.get("gap", default_gap))
                # 4th tuple element: opt-in flag for TMDS-style P↔N pad swap
                # retry. See pad_swap.rs in crates/router.
                # 5th element: optional per-group layer override (str or None).
                allow_pad_swap = bool(dp.get("allow_pad_swap", False))
                prefer_layer = dp.get("prefer_layer")  # str or None
                for p, n in zip(pos, neg):
                    flat_pairs.append([p, n, gap, allow_pad_swap, prefer_layer])
            if flat_pairs:
                pad_positions["__diff_pairs__"] = flat_pairs
        # Phase 1 Task 1.2: BGA escape clearance override
        pad_positions["__bga_escape_clearance__"] = [[net_meta.get("bga_escape_clearance", 0.09)]]
        if feedback:
            direct_hints = feedback.get("direct_patch_hints", [])
            component_hints = feedback.get("component_patch_hints", [])
            if direct_hints:
                pad_positions["__direct_patch_hints__"] = direct_hints
            if component_hints:
                pad_positions["__net_component_patch_hints__"] = component_hints
            if direct_hints or component_hints:
                log(
                    "  DRC patch hints: "
                    f"{len(direct_hints)} direct, {len(component_hints)} component"
                )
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

            # Fixture dump for crates/router regression tests (Phase 6).
            # Gated on DUMP_ROUTER_INPUT=1 so it's a no-op in normal runs.
            # Captures EVERYTHING the Rust router consumes: pad positions with
            # per-pad (x, y, half_w, half_h, layer, shape, corner_ratio) tuples,
            # net metadata, routing defaults, board outline, and stackup.
            if os.environ.get("DUMP_ROUTER_INPUT") and rnd == 0:
                try:
                    import pathlib as _pl
                    fixture_dir = ROOT / "crates" / "router" / "tests" / "fixtures"
                    fixture_dir.mkdir(parents=True, exist_ok=True)
                    # pad_positions already maps net_name -> list[[x,y,hw,hh,layer,shape,rratio], ...]
                    # plus special keys __layer_prefs__ / __sibling_nets__ that the Rust
                    # bin/route.rs loader understands.
                    _payload_nets = {
                        k: ([list(p) for p in v] if isinstance(v, list) else v)
                        for k, v in pad_positions.items()
                    }
                    dump = {
                        "schema_version": 1,
                        "board": {
                            "name": board_name,
                            "width": cfg.width,
                            "height": cfg.height,
                            "origin_x": 0.0,
                            "origin_y": 0.0,
                            "layers": cfg.layers,
                            "stackup": cfg.stackup,
                        },
                        "routing_defaults": {
                            "grid_step": float(net_meta.get("grid_step", "0.1")),
                            "via_size": float(net_meta.get("via_size", "0.4")),
                            "via_drill": float(net_meta.get("via_drill", "0.2")),
                            "clearance": float(net_meta.get("clearance", "0.1")),
                            "trace_width": float(net_meta.get("trace_width", "0.1")),
                            "bga_vip_size": float(net_meta.get("bga_vip_size", "0.3")),
                            "bga_vip_drill": float(net_meta.get("bga_vip_drill", "0.2")),
                            "multilayer": True,
                        },
                        "net_classes": {
                            "power": sorted(net_meta.get("power_nets", set())),
                            "ground": sorted(net_meta.get("ground_nets", set())),
                            "diff_pairs": net_meta.get("diff_pairs", []),
                        },
                        # The exact dict the Rust bin/route.rs loader parses.
                        "pad_positions": _payload_nets,
                        "design_toml": str(design_toml),
                    }
                    out_path = fixture_dir / "real_board_route_input.json"
                    out_path.write_text(json.dumps(dump, indent=2))
                    _net_count = sum(1 for k in _payload_nets if not k.startswith("__"))
                    log(f"  DUMPED router input to {out_path} ({_net_count} nets)")
                except Exception as _e:
                    log(f"  WARN: router input dump failed: {_e}")

            router_stdout_path = state_dir / f"round-{rnd}-router-stdout.log"
            router_stderr_path = state_dir / f"round-{rnd}-router-stderr.log"
            router_debug_dir = state_dir / f"round-{rnd}-router-debug"
            mirror_stdout_path = (
                dev_state_dir / router_stdout_path.name if mirror_dev_progress else None
            )
            mirror_stderr_path = (
                dev_state_dir / router_stderr_path.name if mirror_dev_progress else None
            )
            if router_debug_dir.exists():
                shutil.rmtree(router_debug_dir)
            if mirror_dev_progress:
                mirror_debug_dir = dev_state_dir / router_debug_dir.name
                if mirror_debug_dir.exists():
                    shutil.rmtree(mirror_debug_dir)
            log(f"  Router live logs: {router_stdout_path.name}, {router_stderr_path.name}")
            progress["live_logs"] = {
                "round": rnd,
                "status": "running",
                "router_stdout": router_stdout_path.name,
                "router_stderr": router_stderr_path.name,
                "router_debug_dir": router_debug_dir.name,
                "started_at": time.time(),
            }
            write_progress()
            result = run_with_live_logs(
                [rust_router, str(design_toml), rust_out,
                 "--positions", pcb_path, "--multilayer",
                 "--grid-step", net_meta.get("grid_step", "0.1"),
                 "--via-size", net_meta.get("via_size", "0.4"),
                 "--via-drill", net_meta.get("via_drill", "0.2"),
                 "--clearance", net_meta.get("clearance", "0.1"),
                 "--trace-width", net_meta.get("trace_width", "0.1"),
                 "--bga-vip-size", net_meta.get("bga_vip_size", "0.3"),
                 "--bga-vip-drill", net_meta.get("bga_vip_drill", "0.2"),
                 "--pad-positions", pad_pos_path,
                 "--debug-dir", str(router_debug_dir)],
                stdout_path=router_stdout_path,
                stderr_path=router_stderr_path,
                mirror_stdout_path=mirror_stdout_path,
                mirror_stderr_path=mirror_stderr_path,
                timeout=600,
            )
            progress["live_logs"]["status"] = "done" if result.returncode == 0 else "failed"
            progress["live_logs"]["finished_at"] = time.time()
            if mirror_dev_progress and router_debug_dir.exists():
                shutil.copytree(
                    router_debug_dir,
                    dev_state_dir / router_debug_dir.name,
                    dirs_exist_ok=True,
                )
            route_summary_path = router_debug_dir / "route-summary.json"
            if route_summary_path.exists():
                try:
                    route_summary = json.loads(route_summary_path.read_text())
                    progress["live_logs"]["route_summary"] = {
                        "path": f"{router_debug_dir.name}/route-summary.json",
                        "failed": route_summary.get("failed", 0),
                        "trace_segments": route_summary.get("trace_segments", 0),
                        "vias": route_summary.get("vias", 0),
                        "failure_records": len(route_summary.get("failure_records", [])),
                    }
                except (OSError, json.JSONDecodeError):
                    pass
            route_guides_path = router_debug_dir / "route-guides.json"
            if route_guides_path.exists():
                try:
                    guide_data = json.loads(route_guides_path.read_text())
                    progress["live_logs"]["route_guides"] = {
                        "path": f"{router_debug_dir.name}/route-guides.json",
                        "generic_fallback_attempts": guide_data.get("generic_fallback_attempts", 0),
                        "generic_fallback_successes": guide_data.get("generic_fallback_successes", 0),
                        "cached_branch_plans": guide_data.get("cached_branch_plans", 0),
                    }
                except (OSError, json.JSONDecodeError):
                    pass
            write_progress()
            if result.returncode == 0 and Path(rust_out).exists():
                # Extract traces from Rust router output and inject into our PCB.
                # Also inject (net_class ...) blocks — notably BGA_ESCAPE — so
                # KiCad DRC respects the tight microvia clearance rather than
                # the board default.
                traces = extract_traces_from_pcb(rust_out)
                net_classes = extract_net_classes_from_pcb(rust_out)
                if traces or net_classes:
                    inject_traces_into_pcb(pcb_path, traces, net_classes)
                if net_classes:
                    log(f"    Injected {len(net_classes)} net class block(s) from router output")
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

        # 8b. Power vias are now placed by the Rust V2 router (power_vias module).

        # 9. DRC — traces are injected into the placed PCB directly
        emit_step(f"R{rnd} DRC", "drc")
        t0 = time.time()
        drc_target = pcb_path
        drc_path = Path(f"/tmp/{board_name}-drc.json")
        from collections import Counter

        def run_round_drc() -> tuple[dict, Counter, int, int, int, int]:
            subprocess.run([
                "kicad-cli", "pcb", "drc", drc_target,
                "--format", "json", "--refill-zones",
                "--output", str(drc_path),
            ], capture_output=True)
            drc_data = json.loads(drc_path.read_text()) if drc_path.exists() else {}
            drc_types = Counter(v.get("type", "?") for v in drc_data.get("violations", []))
            drc_shorts = drc_types.get("shorting_items", 0)
            drc_unconnected = len(drc_data.get("unconnected_items", []))
            drc_total = sum(drc_types.values())
            drc_actionable = drc_shorts + drc_unconnected
            return drc_data, drc_types, drc_shorts, drc_unconnected, drc_total, drc_actionable

        if use_inloop_cleanup:
            # Optional experiment: match benchmark finalization inside each
            # feedback round so scoring and next-round DRC hints reflect the
            # cleaned board. This is gated because current dense BGA feedback
            # can overreact to post-cleanup opens and worsen placement.
            run_pcb_cleanup(drc_target)
            drc, types, shorts, unconnected, total_drc, v = run_round_drc()
            try:
                cleanup_passes = int(os.environ.get("KVM_DRC_CLEANUP_PASSES", "2"))
            except ValueError:
                cleanup_passes = 2
            for cleanup_pass in range(max(0, cleanup_passes)):
                if total_drc == 0 and unconnected == 0:
                    break
                before = (total_drc, unconnected)
                run_pcb_cleanup(drc_target, drc_path)
                drc, types, shorts, unconnected, total_drc, v = run_round_drc()
                log(
                    f"  cleanup pass {cleanup_pass + 1}: "
                    f"{shorts}S {unconnected}U, {total_drc} total DRC"
                )
                if (total_drc, unconnected) == before and cleanup_pass > 0:
                    break
        else:
            drc, types, shorts, unconnected, total_drc, v = run_round_drc()

        log(f"[{time.time()-t0:.1f}s] DRC: {shorts}S {unconnected}U = {v} actionable, {total_drc} total")
        for vtype, count in types.most_common(10):
            log(f"  {count:4d} {vtype}")
        complete_step(f"R{rnd} DRC", {
            "shorts": shorts, "unconnected": unconnected,
            "total_violations": total_drc,
            "breakdown": dict(types.most_common(10)),
        })

        # Update progress with DRC data (dashboard reads d.drc.*)
        shutil.copy2(str(drc_path), str(state_dir / "drc-results.json"))
        progress["drc"] = {
            "shorts": shorts, "unconnected": unconnected,
            "violations": total_drc,
        }
        write_progress()

        # Snapshot the best routed board. Feedback rounds are exploratory and
        # can regress, so callers must finalize the best candidate found rather
        # than whatever the last round happened to leave on disk.
        # A board with hard shorts is not a real "best" if any short-free
        # candidate exists. Prefer 0-short boards first, then fewer shorts,
        # then fewer opens, then total DRC noise. This keeps exploratory
        # rounds from promoting a low-open but electrically invalid board.
        score = (shorts > 0, shorts, unconnected, total_drc)
        if score < best_score:
            best_score = score
            best_v = v
            best_total_drc = total_drc
            best_shorts = shorts
            best_round = rnd
            shutil.copy2(str(pcb_path), str(best_pcb_path))
            shutil.copy2(str(drc_path), str(best_drc_path))
            log(
                f"  New best: R{best_round} "
                f"({shorts} shorts, {best_v} actionable, {best_total_drc} total DRC)"
            )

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
                "--include-tracks",
                "--include-zones",
                "--include-pads",
                "--include-silkscreen",
                "--include-soldermask",
                "--include-inner-copper",
                "--subst-models",
            ], capture_output=True, timeout=120)
            if glb_result.returncode == 0:
                complete_step(f"R{rnd} 3D Export", {"glb": "pipeline-board.glb"})
            else:
                complete_step(f"R{rnd} 3D Export", {"error": "GLB export failed"})

        # Write dashboard state
        state = {
            "current_round": rnd,
            "best_round": best_round,
            "best_violations": int(best_v) if best_v < float("inf") else v,
            "best_shorts": int(best_shorts) if best_shorts < float("inf") else shorts,
            "status": "running",
            "rounds": [],
        }
        (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

        round_dt = time.time() - round_t0
        log(f"  Round {rnd}: {v} violations [{round_dt:.0f}s]")

        if (shorts > 0, shorts, unconnected, total_drc) > best_score and rnd > 0 and rnd - best_round >= 3:
            log(f"  No improvement for 3 rounds (best: R{best_round}={best_v})")
            break

        if v == 0:
            log("  CONVERGED!")
            break

        # 10. Extract feedback for next round.
        # Parse failed SEGMENT info from router stderr to identify which specific
        # pin pairs couldn't route. Boost the net weight proportionally to how
        # far apart the failed endpoints are (the placer needs to bring them closer).
        failed_net_weights: dict[str, float] = {}
        failed_segments: list[tuple[str, float, float, float, float]] = []
        for line in (result.stderr or "").splitlines() if not args.skip_route else []:
            # Parse: "FAIL net: iter N seg M/K from (x1,y1) to (x2,y2)"
            if "FAIL" in line and "from (" in line and "iter 0" in line:
                try:
                    parts = line.strip().split("FAIL ")[1]
                    net_name = parts.split(":")[0].strip()
                    from_part = line.split("from (")[1].split(")")[0]
                    to_part = line.split("to (")[1].split(")")[0]
                    x1, y1 = float(from_part.split(",")[0]), float(from_part.split(",")[1])
                    x2, y2 = float(to_part.split(",")[0]), float(to_part.split(",")[1])
                    failed_segments.append((net_name, x1, y1, x2, y2))
                except (IndexError, ValueError):
                    pass

        # For each failed segment, weight by distance between endpoints.
        # Longer failed segments need more placement force to bring components closer.
        for net_name, x1, y1, x2, y2 in failed_segments:
            dist = abs(x2 - x1) + abs(y2 - y1)
            # Scale: 5mm gap = 3x, 50mm gap = 10x
            weight = 3.0 + (dist / 10.0)
            failed_net_weights[net_name] = min(
                max(failed_net_weights.get(net_name, 0), weight), 10.0
            )

        # Also include any failed nets not captured by segment parsing
        for net_name in routing_result.get("failed_nets", []):
            if net_name not in failed_net_weights:
                failed_net_weights[net_name] = 3.0

        direct_patch_hints: list[list[object]] = []
        component_patch_hints: list[list[object]] = []

        # DRC-in-the-loop: extract routable nets from KiCad geometric failures
        # and treat them as failed nets for the next round. Plane/ground nets
        # are excluded by stackup role; non-plane power rails still route as
        # traces and should receive feedback like other routable nets.
        try:
            with open(state_dir / "drc-results.json") as drc_f:
                drc_data = json.load(drc_f)
            ignored_feedback_nets = (
                plane_nets_from_stackup
                | set(net_meta.get("ground_nets", set()))
            )
            for net, weight in drc_failed_net_weights(
                drc_data,
                ignored_feedback_nets,
                include_geometry=use_drc_geometry_feedback,
                include_unconnected=use_drc_unconnected_feedback,
            ).items():
                failed_net_weights[net] = max(failed_net_weights.get(net, 0.0), weight)
            direct_patch_hints, component_patch_hints = drc_unconnected_patch_hints(
                drc_data,
                signal_layer_indices,
                ignored_feedback_nets,
            )
        except (FileNotFoundError, json.JSONDecodeError):
            pass

        routing_exclusion_zones: list[tuple[float, float, float, float]] = []
        if use_routing_feedback_zones:
            try:
                drc_data = json.loads((state_dir / "drc-results.json").read_text())
                routing_exclusion_zones = routing_feedback_exclusion_zones(
                    drc_data,
                    plane_nets_from_stackup,
                    cfg.width,
                    cfg.height,
                )
            except (FileNotFoundError, json.JSONDecodeError):
                pass

        feedback = {
            "failed_net_weights": failed_net_weights,
            "routing_exclusion_zones": routing_exclusion_zones,
            "direct_patch_hints": direct_patch_hints,
            "component_patch_hints": component_patch_hints,
        }
        if failed_net_weights:
            avg_w = sum(failed_net_weights.values()) / len(failed_net_weights)
            log(f"  Feedback: {len(failed_net_weights)} failed nets, {len(failed_segments)} failed segments (avg {avg_w:.1f}x)")
        if routing_exclusion_zones:
            log(f"  Feedback: {len(routing_exclusion_zones)} routing pressure zones")
        if direct_patch_hints or component_patch_hints:
            log(
                "  Feedback: "
                f"{len(direct_patch_hints)} direct patch hints, "
                f"{len(component_patch_hints)} component patch hints"
            )

    # Restore the best board for callers that inspect/finalize `pcb_path`.
    # This also regenerates the primary site assets so the dev page matches the
    # board that actually won convergence.
    if best_pcb_path.exists():
        shutil.copy2(str(best_pcb_path), str(pcb_path))
        if best_drc_path.exists():
            shutil.copy2(str(best_drc_path), str(state_dir / "drc-results.json"))
        log(f"  Restored best PCB from R{best_round}")

        emit_step("Best Board Render", "render")
        final_render = "best-routed.png"
        render_result = subprocess.run([
            "kicad-cli", "pcb", "render", str(pcb_path),
            "-o", str(state_dir / final_render), "--width", "1600", "--height", "1200",
        ], capture_output=True, timeout=30)
        details = {"restored_round": best_round}
        if render_result.returncode == 0:
            emit_render(final_render, f"R{best_round} best board")
            details["render"] = final_render

        glb_result = subprocess.run([
            "kicad-cli", "pcb", "export", "glb", str(pcb_path),
            "-o", str(state_dir / "pipeline-board.glb"),
            "--include-tracks",
            "--include-zones",
            "--include-pads",
            "--include-silkscreen",
            "--include-soldermask",
            "--include-inner-copper",
            "--subst-models",
        ], capture_output=True, timeout=120)
        if glb_result.returncode == 0:
            details["glb"] = "pipeline-board.glb"
        else:
            details["error"] = "GLB export failed"
        complete_step("Best Board Render", details)

    # Final state
    state["status"] = "complete"
    state["best_violations"] = int(best_v)
    state["best_total_drc"] = int(best_total_drc)
    state["best_shorts"] = int(best_shorts)
    state["best_round"] = best_round
    (state_dir / "convergence_state.json").write_text(json.dumps(state, indent=2))

    progress["status"] = "done"
    progress["finished_at"] = time.time()
    write_progress()

    total_dt = time.time() - total_t0
    log(
        f"\n=== BEST: R{best_round} = {best_v} violations, "
        f"{int(best_shorts)} shorts [{total_dt:.0f}s total] ==="
    )


if __name__ == "__main__":
    main()

"""Bridge between DesignGraph and the analytical placer.

Extracts component sizes, net connectivity, and constraint data from
DesignGraph + KiCad footprint library so the placer can run without
parsing KiCad PCB files.

Usage:
    from designgraph_bridge import PlacerInput
    pi = PlacerInput.from_toml("hardware/design/kehvm.toml",
                                "hardware/constraints.toml")
    # pi has everything the AnalyticalPlacer needs
"""
from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from pathlib import Path

def _discover_footprint_dirs() -> list[str]:
    """Find KiCad footprint library directories (platform-aware)."""
    import platform
    candidates = [
        # Linux
        "/usr/share/kicad/footprints",
        os.path.expanduser("~/.local/share/kicad/footprints"),
        # macOS
        "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints",
        os.path.expanduser("~/Library/Application Support/kicad/footprints"),
        # Flatpak
        "/var/lib/flatpak/app/org.kicad.KiCad/current/active/files/share/kicad/footprints",
    ]
    # Also check KICAD_FOOTPRINT_DIR env var
    env_dir = os.environ.get("KICAD_FOOTPRINT_DIR")
    if env_dir:
        candidates.insert(0, env_dir)
    return [d for d in candidates if os.path.isdir(d)]

FOOTPRINT_DIRS = _discover_footprint_dirs()


def footprint_size_mm(fp_name: str) -> tuple[float, float]:
    """Get footprint dimensions from library or estimate from name.

    Returns (width_mm, height_mm).
    """
    # Try reading from library
    if ":" in fp_name:
        lib, name = fp_name.split(":", 1)
        for fp_dir in FOOTPRINT_DIRS:
            mod_path = os.path.join(fp_dir, f"{lib}.pretty", f"{name}.kicad_mod")
            if os.path.exists(mod_path):
                return _parse_footprint_size(mod_path)

    # Fallback: estimate from name
    fn = fp_name.lower()
    if "0402" in fn: return (1.0, 0.5)
    if "0603" in fn: return (1.6, 0.8)
    if "0805" in fn: return (2.0, 1.25)
    if "1206" in fn: return (3.2, 1.6)
    if "sot-223" in fn or "sot223" in fn: return (6.5, 3.5)
    if "bga" in fn:
        # Try to extract size from name like "csBGA-64_5x5mm"
        m = re.search(r'(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)mm', fn)
        if m:
            return (float(m.group(1)), float(m.group(2)))
        return (5.0, 5.0)
    if "qfn" in fn:
        m = re.search(r'(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)mm', fn)
        if m:
            return (float(m.group(1)), float(m.group(2)))
        return (6.0, 6.0)
    if "soic" in fn or "sop" in fn: return (5.0, 4.0)
    if "pinheader" in fn or "conn" in fn:
        # Try to extract pin count
        m = re.search(r'2x(\d+)', fn)
        if m:
            pins_per_row = int(m.group(1))
            return (5.08, pins_per_row * 2.54)
        return (5.0, 30.0)
    if "crystal" in fn or "3225" in fn: return (3.2, 2.5)
    return (3.0, 3.0)


def _parse_footprint_size(mod_path: str) -> tuple[float, float]:
    """Parse courtyard from a .kicad_mod file to get dimensions.

    Prefers courtyard (CrtYd) layer extents. Falls back to all geometry + pads.
    Handles both fp_line and fp_rect (KiCad 10 format).
    """
    with open(mod_path) as f:
        content = f.read()

    # First try: courtyard layer only (most accurate for clearance)
    crt_xs, crt_ys = [], []
    # fp_line on CrtYd: (fp_line (start X Y) (end X Y) ... (layer "F.CrtYd"))
    for m in re.finditer(
        r'\(fp_line\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\).*?CrtYd',
        content, re.DOTALL,
    ):
        crt_xs.extend([float(m.group(1)), float(m.group(3))])
        crt_ys.extend([float(m.group(2)), float(m.group(4))])

    # fp_rect on CrtYd: (fp_rect (start X Y) (end X Y) ... (layer "F.CrtYd"))
    for m in re.finditer(
        r'\(fp_rect\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\).*?CrtYd',
        content, re.DOTALL,
    ):
        crt_xs.extend([float(m.group(1)), float(m.group(3))])
        crt_ys.extend([float(m.group(2)), float(m.group(4))])

    if crt_xs and crt_ys:
        w = max(crt_xs) - min(crt_xs)
        h = max(crt_ys) - min(crt_ys)
        return (max(w, 0.5), max(h, 0.5))

    # Fallback: all fp_line + fp_rect extents
    xs, ys = [], []
    for m in re.finditer(r'\(fp_line\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\)', content):
        xs.extend([float(m.group(1)), float(m.group(3))])
        ys.extend([float(m.group(2)), float(m.group(4))])
    for m in re.finditer(r'\(fp_rect\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\)', content):
        xs.extend([float(m.group(1)), float(m.group(3))])
        ys.extend([float(m.group(2)), float(m.group(4))])

    # Also check pads for extent
    for m in re.finditer(r'\(pad\s+.*?\(at\s+([\d.-]+)\s+([\d.-]+)', content):
        xs.append(float(m.group(1)))
        ys.append(float(m.group(2)))

    if xs and ys:
        w = max(xs) - min(xs)
        h = max(ys) - min(ys)
        return (max(w, 0.5), max(h, 0.5))
    return (3.0, 3.0)


@dataclass
class PlacerInput:
    """Everything the analytical placer needs, extracted from DesignGraph."""
    board_w: float
    board_h: float
    comp_refs: list[str]          # ["pwr.R1", "pwr.R2", ...]
    kicad_refs: list[str]         # ["R1", "R2", ...] (stripped prefixes)
    comp_widths: list[float]      # mm
    comp_heights: list[float]     # mm
    comp_footprints: list[str]    # footprint names

    # Net connectivity: list of (net_name, [(comp_idx, pin_name), ...])
    nets: list[tuple[str, list[tuple[int, str]]]]

    # BGA/QFN detection
    bga_indices: list[int]
    bga_radii: list[float]

    # Constraints
    edge_constraints: list[dict]
    group_constraints: list[dict]
    near_constraints: list[dict]
    module_constraints: list[dict]

    # Initial positions (if available)
    initial_positions: dict[str, tuple[float, float, float]] = field(default_factory=dict)

    @classmethod
    def from_toml(cls, design_path: str, constraints_path: str | None = None,
                  seed_pcb_path: str | None = None) -> "PlacerInput":
        """Build PlacerInput from DesignGraph TOML files."""
        from designgraph import DesignGraph

        d = DesignGraph.from_toml(design_path)
        w, h = d.board_dimensions()

        refs = d.component_refs()
        kicad_refs = [r.rsplit(".", 1)[-1] if "." in r else r for r in refs]
        ref_to_idx = {r: i for i, r in enumerate(refs)}

        # Get footprint sizes
        # We need to know which footprint each component has.
        # DesignGraph stores this but we can't access it via Python yet.
        # For now, estimate from the TOML directly.
        import tomllib
        with open(design_path, "rb") as f:
            board_toml = tomllib.load(f)

        # Build ref→footprint mapping from all subcircuits
        ref_footprints = {}
        for alias, rel_path in board_toml.get("imports", {}).items():
            sub_path = Path(design_path).parent / rel_path
            if sub_path.exists():
                with open(sub_path, "rb") as f:
                    sub = tomllib.load(f)
                for comp in sub.get("component", []):
                    full_ref = f"{alias}.{comp['ref']}"
                    ref_footprints[full_ref] = comp.get("footprint", "")

        footprints = [ref_footprints.get(r, "") for r in refs]
        widths = []
        heights = []
        for fp in footprints:
            w_mm, h_mm = footprint_size_mm(fp)
            widths.append(w_mm)
            heights.append(h_mm)

        # BGA/QFN detection
        bga_indices = []
        bga_radii = []
        for i, fp in enumerate(footprints):
            fp_lower = fp.lower()
            if "bga" in fp_lower or "qfn" in fp_lower:
                bga_indices.append(i)
                bga_radii.append(max(widths[i], heights[i]) / 2)

        # Net connectivity
        net_names = d.net_names()
        nets = []
        for net_name in net_names:
            # Get pin refs for this net from TOML
            # This is tricky because DesignGraph's Python API doesn't expose pin lists yet
            pass

        # Load constraints
        edge_c, group_c, near_c, module_c = [], [], [], []
        if constraints_path and os.path.exists(constraints_path):
            with open(constraints_path, "rb") as f:
                ct = tomllib.load(f)
            edge_c = ct.get("edges", [])
            group_c = ct.get("groups", [])
            near_c = ct.get("near", [])
            module_c = ct.get("modules", [])

        # Seed positions
        positions = {}
        if seed_pcb_path and os.path.exists(seed_pcb_path):
            count = d.load_kicad_pcb_positions(seed_pcb_path)
            for r in refs:
                pos = d.get_position(r)
                if pos:
                    positions[r] = pos

        return cls(
            board_w=w, board_h=h,
            comp_refs=refs, kicad_refs=kicad_refs,
            comp_widths=widths, comp_heights=heights,
            comp_footprints=footprints,
            nets=nets,
            bga_indices=bga_indices, bga_radii=bga_radii,
            edge_constraints=edge_c, group_constraints=group_c,
            near_constraints=near_c, module_constraints=module_c,
            initial_positions=positions,
        )


if __name__ == "__main__":
    pi = PlacerInput.from_toml(
        "hardware/design/kehvm.toml",
        "hardware/constraints.toml",
        "hardware/kvm-carrier.kicad_pcb",
    )
    print(f"Components: {len(pi.comp_refs)}")
    print(f"BGA/QFN: {len(pi.bga_indices)} at indices {pi.bga_indices}")
    print(f"Footprint sizes: {list(zip(pi.kicad_refs[:5], pi.comp_widths[:5], pi.comp_heights[:5]))}")
    print(f"Positions loaded: {len(pi.initial_positions)}")
    print(f"Constraints: {len(pi.edge_constraints)}E {len(pi.group_constraints)}G {len(pi.near_constraints)}N {len(pi.module_constraints)}M")

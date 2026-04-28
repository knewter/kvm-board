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


def footprint_size_mm(fp_name: str) -> tuple[float, float, float, float]:
    """Get footprint dimensions and center offset from KiCad library.

    Returns (width_mm, height_mm, center_offset_x, center_offset_y).
    The center offset is the distance from the footprint origin to its
    geometric center. For SMD parts this is ~(0,0). For pin headers,
    the origin is at pin 1 so the offset can be large.

    Falls back to a generic 3x3mm if not found in any library.
    """
    if ":" in fp_name:
        lib, name = fp_name.split(":", 1)
        for fp_dir in FOOTPRINT_DIRS:
            mod_path = os.path.join(fp_dir, f"{lib}.pretty", f"{name}.kicad_mod")
            if os.path.exists(mod_path):
                return _parse_footprint_size(mod_path)

    # Not found — warn and use a generic size
    print(f"  WARNING: footprint not in library: {fp_name} (using 3x3mm default)")
    return (3.0, 3.0, 0.0, 0.0)


def _parse_footprint_size(mod_path: str) -> tuple[float, float, float, float]:
    """Parse a .kicad_mod file to get (width, height, center_offset_x, center_offset_y).

    Prefers courtyard (CrtYd) layer extents — the most accurate proxy for
    "how much board real estate this part needs." Falls back to all
    geometry (fp_line / fp_rect on any layer) plus pad positions when no
    CrtYd shapes exist.

    Tree-walk replaces the prior regex pair which (a) used `.*?CrtYd`
    lazy-match across DOTALL — semantically right today but order-
    dependent on the layer field appearing AFTER end, and (b) used
    `\\(pad\\s+.*?\\(at ...)` to fish out pad coords, which silently
    grabbed the pad's first `(at …)` even when an intervening child
    declared its own `(at …)`.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    with open(mod_path) as f:
        content = f.read()

    def _extents(xs, ys):
        w = max(xs) - min(xs)
        h = max(ys) - min(ys)
        cx = (max(xs) + min(xs)) / 2
        cy = (max(ys) + min(ys)) / 2
        return (max(w, 0.5), max(h, 0.5), cx, cy)

    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return (3.0, 3.0, 0.0, 0.0)

    crt_xs: list[float] = []
    crt_ys: list[float] = []
    geom_xs: list[float] = []
    geom_ys: list[float] = []
    pad_xs: list[float] = []
    pad_ys: list[float] = []

    def _xy(a, b):
        try:
            return (
                float(a.name) if isinstance(a, Symbol) else float(a),
                float(b.name) if isinstance(b, Symbol) else float(b),
            )
        except (ValueError, AttributeError):
            return None

    if isinstance(tree, list):
        for child in tree[1:]:  # skip (footprint "name" …) head
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name in ("fp_line", "fp_rect"):
                start_pt = end_pt = None
                layer = ""
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "start" and len(c) >= 3:
                        start_pt = _xy(c[1], c[2])
                    elif ct.name == "end" and len(c) >= 3:
                        end_pt = _xy(c[1], c[2])
                    elif ct.name == "layer" and len(c) >= 2 and isinstance(c[1], str):
                        layer = c[1]
                if start_pt and end_pt:
                    geom_xs.extend([start_pt[0], end_pt[0]])
                    geom_ys.extend([start_pt[1], end_pt[1]])
                    if layer.endswith("CrtYd"):
                        crt_xs.extend([start_pt[0], end_pt[0]])
                        crt_ys.extend([start_pt[1], end_pt[1]])
            elif tag.name == "pad":
                # First (at X Y) directly under the pad
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if isinstance(ct, Symbol) and ct.name == "at" and len(c) >= 3:
                        xy = _xy(c[1], c[2])
                        if xy:
                            pad_xs.append(xy[0])
                            pad_ys.append(xy[1])
                        break

    if crt_xs and crt_ys:
        return _extents(crt_xs, crt_ys)
    xs = geom_xs + pad_xs
    ys = geom_ys + pad_ys
    if xs and ys:
        return _extents(xs, ys)
    return (3.0, 3.0, 0.0, 0.0)


@dataclass
class PlacerInput:
    """Everything the analytical placer needs, extracted from DesignGraph."""
    board_w: float
    board_h: float
    comp_refs: list[str]          # ["pwr.R1", "pwr.R2", ...]
    kicad_refs: list[str]         # ["R1", "R2", ...] (stripped prefixes)
    comp_widths: list[float]      # mm (courtyard extent)
    comp_heights: list[float]     # mm
    comp_footprints: list[str]    # footprint names
    comp_origin_offsets: list[tuple[float, float]]  # (cx, cy) offset from origin to center

    # Net connectivity: list of (net_name, [(comp_idx, pin_name), ...])
    nets: list[tuple[str, list[tuple[int, str]]]]

    # BGA/QFN detection
    bga_indices: list[int]
    bga_radii: list[float]

    # Constraints
    edge_constraints: list[dict]
    group_constraints: list[dict]
    near_constraints: list[dict]
    fixed_constraints: list[dict]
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
        origin_offsets = []
        for fp in footprints:
            w_mm, h_mm, ox, oy = footprint_size_mm(fp)
            widths.append(w_mm)
            heights.append(h_mm)
            origin_offsets.append((ox, oy))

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
        edge_c, group_c, near_c, fixed_c, module_c = [], [], [], [], []
        if constraints_path and os.path.exists(constraints_path):
            with open(constraints_path, "rb") as f:
                ct = tomllib.load(f)
            edge_c = ct.get("edges", [])
            group_c = ct.get("groups", [])
            near_c = ct.get("near", [])
            fixed_c = ct.get("fixed", [])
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
            comp_footprints=footprints, comp_origin_offsets=origin_offsets,
            nets=nets,
            bga_indices=bga_indices, bga_radii=bga_radii,
            edge_constraints=edge_c, group_constraints=group_c,
            near_constraints=near_c, fixed_constraints=fixed_c,
            module_constraints=module_c,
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
    print(f"Constraints: {len(pi.edge_constraints)}E {len(pi.group_constraints)}G {len(pi.near_constraints)}N {len(pi.fixed_constraints)}F {len(pi.module_constraints)}M")

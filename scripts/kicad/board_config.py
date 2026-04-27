# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Board configuration dataclass — dimensions, layer stackup, silkscreen theme.

Loads board dimensions and stackup from the design TOML when possible,
falls back to sensible defaults for 4-layer boards.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

# Page dimensions in mm (ISO standard)
_PAGE_SIZES: dict[str, tuple[float, float]] = {
    "A4": (297.0, 210.0),
    "A3": (420.0, 297.0),
    "A2": (594.0, 420.0),
    "Letter": (279.4, 215.9),
}

_TITLE_BLOCK_OFFSET = 10.0  # mm


def _stackup_for_layers(layers: int, plane_nets: dict[str, str] | None = None) -> dict:
    """Generate a default stackup for the given layer count.

    plane_nets maps layer names to net names, e.g. {"In1.Cu": "GND"}.
    """
    if layers == 2:
        return {
            "F.Cu": {"type": "signal", "net": None, "pour": "GND"},
            "B.Cu": {"type": "signal", "net": None, "pour": "GND"},
        }

    nets = plane_nets or {}
    stackup = {"F.Cu": {"type": "signal", "net": None, "pour": "GND"}}
    for i in range(1, layers - 1):
        name = f"In{i}.Cu"
        net = nets.get(name, "GND" if i == 1 else None)
        stackup[name] = {"type": "plane" if net else "signal", "net": net}
    stackup["B.Cu"] = {"type": "signal", "net": None, "pour": "GND"}
    return stackup


def _stackup_from_entries(entries: list[str]) -> dict:
    """Preserve the explicit TOML stackup order and plane annotations."""
    stackup: dict = {}
    for raw in entries:
        if ":" in raw:
            layer, net = raw.split(":", 1)
            stackup[layer] = {"type": "plane", "net": net}
        else:
            # Unannotated layers are routable signal layers. Add GND pours only
            # on outer layers; inner signal layers should not silently become
            # planes just because they are first in the stack.
            layer_cfg = {"type": "signal", "net": None}
            if raw in {"F.Cu", "B.Cu"}:
                layer_cfg["pour"] = "GND"
            stackup[raw] = layer_cfg
    return stackup


def _load_theme(constraints_path: str | Path | None = None) -> dict:
    """Load theme from constraints.toml [board] section."""
    board = {}
    if constraints_path and Path(constraints_path).exists():
        try:
            import tomllib
            with open(constraints_path, "rb") as f:
                board = tomllib.load(f).get("board", {})
        except Exception:
            pass
    name = board.get("name", "Board")
    return {
        "name":      name,
        "subtitle":  board.get("description", ""),
        "rev":       board.get("revision", "0.1"),
        "date":      board.get("date", ""),
        "url":       board.get("url", ""),
        "font":      board.get("font", "default"),
        "style":     board.get("style", "default"),
        "back_text": board.get("back_text", [name, "OPEN HARDWARE"]),
    }


@dataclass
class BoardConfig:
    width:   float = 100.0   # mm — override from TOML or CLI
    height:  float = 100.0   # mm
    layers:  int   = 4
    page:    str   = "A4"    # page size for origin calculation

    # Legalization
    min_component_clearance: float = 1.0   # mm — gap between component courtyards
    edge_margin: float = 1.0               # mm — component edge to board edge
    max_legalization_iterations: int = 500
    legalization_stall_window: int = 50

    # Analytical placement
    analytical_max_iterations: int = 5000
    analytical_gamma_step: int = 200
    analytical_target_overflow: float = 0.30
    analytical_density_bin_size: float = 1.0  # mm
    analytical_rudy_interval: int = 50
    analytical_hpwl_weight: float = 1.0
    analytical_density_weight: float = 2.0    # weight for density spreading
    analytical_bga_weight: float = 0.5
    analytical_macro_halo_mm: float = 0.5
    analytical_net_crossing_weight: float = 1.0
    analytical_net_crossing_overflow_threshold: float = 0.30
    analytical_lr_scale: float = 1.0
    analytical_near_weight: float = 1.0
    analytical_nesterov_momentum: float = 0.9
    analytical_target_density: float = 0.5    # target bin utilization

    stackup: dict = field(default_factory=dict)
    theme:   dict = field(default_factory=dict)

    @property
    def origin_x(self) -> float:
        """Center board horizontally on the page."""
        page_width, _ = _PAGE_SIZES.get(self.page, (297.0, 210.0))
        return (page_width - self.width) / 2.0

    @property
    def origin_y(self) -> float:
        """Center board vertically with title block offset."""
        _, page_height = _PAGE_SIZES.get(self.page, (297.0, 210.0))
        return (page_height - self.height) / 2.0 - _TITLE_BLOCK_OFFSET

    @classmethod
    def from_toml(cls, design_path: str | Path, constraints_path: str | Path | None = None) -> "BoardConfig":
        """Load board config from a design TOML file.

        Reads [board] section for width, height, layers, and stackup.
        Reads constraints TOML for theme/silkscreen settings.
        """
        import tomllib

        design_path = Path(design_path)
        board = {}
        if design_path.exists():
            with open(design_path, "rb") as f:
                board = tomllib.load(f).get("board", {})

        layers = board.get("layers", 4)
        stackup_entries = board.get("stackup", [])
        if stackup_entries and all(isinstance(entry, str) for entry in stackup_entries):
            stackup = _stackup_from_entries(stackup_entries)
        else:
            plane_nets = {}
            for entry in stackup_entries:
                if isinstance(entry, dict):
                    name = entry.get("layer", "")
                    net = entry.get("net")
                    if net:
                        plane_nets[name] = net

            stackup = _stackup_for_layers(layers, plane_nets)

        # Derive constraints path if not given
        if constraints_path is None:
            constraints_path = design_path.parent.parent / "constraints.toml"

        theme = _load_theme(constraints_path)

        return cls(
            width=board.get("width", 100.0),
            height=board.get("height", 100.0),
            layers=layers,
            stackup=stackup,
            theme=theme,
        )

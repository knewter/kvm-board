# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Board configuration dataclass — dimensions, layer stackup, USGC silkscreen theme."""

from dataclasses import dataclass, field
from typing import Optional

# Page dimensions in mm
_PAGE_SIZES: dict[str, tuple[float, float]] = {
    "A4": (297.0, 210.0),
    "A3": (420.0, 297.0),
}

_TITLE_BLOCK_OFFSET = 10.0  # mm


def _default_stackup() -> dict:
    # 6-layer: F.Cu / In1.Cu(GND) / In2.Cu(+3V3) / In3.Cu(signal) / In4.Cu(signal) / B.Cu
    # KiCad adds In3+In4 when going 4→6 layers. In1 and In2 keep their assignments.
    # Inner signal layers (In3, In4) have GND pour for return paths.
    return {
        "F.Cu":   {"type": "signal", "net": None, "pour": "GND"},
        "In1.Cu": {"type": "plane",  "net": "GND"},
        "In2.Cu": {"type": "plane",  "net": "+3V3"},
        "In3.Cu": {"type": "signal", "net": None, "pour": "GND"},
        "In4.Cu": {"type": "signal", "net": None, "pour": "GND"},
        "B.Cu":   {"type": "signal", "net": None, "pour": "GND"},
    }


def _default_theme() -> dict:
    return {
        "name":      "kehVM",
        "rev":       "0.1",
        "date":      "2026-03",
        "url":       "KVM.DBA.WTF",
        "font":      "JetBrains Mono",
        "style":     "usgc",
        "back_text": ["kehVM", "KVM.DBA.WTF", "OPEN HARDWARE"],
    }


@dataclass
class BoardConfig:
    width:   float = 120.0   # mm
    height:  float = 92.0    # mm
    layers:  int   = 6
    page:    str   = "A4"    # page size for origin calculation

    density_grid_cell_size: float = 2.5  # mm
    max_legalization_iterations: int = 500
    legalization_stall_window: int = 50

    # Analytical placement (V4)
    analytical_max_iterations: int = 5000
    analytical_gamma_step: int = 200        # iterations between γ doublings
    analytical_target_overflow: float = 0.30
    analytical_density_bin_size: float = 1.0  # mm
    analytical_rudy_interval: int = 50       # iterations between RUDY updates
    analytical_hpwl_weight: float = 1.0
    analytical_density_weight: float = 0.01  # initial, adjusted by overflow feedback
    analytical_bga_weight: float = 0.5
    analytical_near_weight: float = 1.0
    analytical_rotation_rounds: int = 3
    analytical_nesterov_lr: float = 0.05     # learning rate (in micron-space)
    analytical_nesterov_momentum: float = 0.9

    stackup: dict = field(default_factory=_default_stackup)
    theme:   dict = field(default_factory=_default_theme)

    @property
    def origin_x(self) -> float:
        """Center board horizontally on the page."""
        page_width, _ = _PAGE_SIZES[self.page]
        return (page_width - self.width) / 2.0

    @property
    def origin_y(self) -> float:
        """Center board vertically with title block offset."""
        _, page_height = _PAGE_SIZES[self.page]
        return (page_height - self.height) / 2.0 - _TITLE_BLOCK_OFFSET

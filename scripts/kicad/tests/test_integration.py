"""Integration test — runs full placement pipeline with mock data."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from constraints import ManufacturingConstraint, Constraints, GroupConstraint
from board_config import BoardConfig
from placer.occupied import PlacementState
from placer.groups import place_group
from placer.feasible import find_placement_position
from placer.legalize import legalize, LegalizationError


def test_full_pipeline_no_overlaps():
    """Simulate placing ~20 components and verify zero overlaps."""
    cfg = BoardConfig(width=100, height=80)
    c = Constraints()
    c.manufacturing(min_component_clearance=0.5, min_edge_clearance=0.3)
    c.module("ESP32", headers=["J3", "J4"], spacing=25, edge="left")
    c.module("DuoS", headers=["J1", "J2"], spacing=25, edge="right")
    c.group("power_3v3", refs=["U1", "C2", "C3"], zone="under_module:ESP32",
            stack="vertical", spacing=4)
    c.group("tc358743", refs=["U5", "X1", "R4", "R5"], zone="center",
            stack="vertical", spacing=4)
    c.group("usb_hub", refs=["U6", "X2", "R8"], zone="under_module:DuoS",
            stack="vertical", spacing=4)

    state = PlacementState(cfg.width, cfg.height, c.mfg())

    # Phase 1a: place module headers (mock sizes)
    fp_sizes = {
        "J3": (6, 52), "J4": (6, 52), "J1": (6, 34), "J2": (6, 34),
        "U1": (9, 7), "C2": (2, 1), "C3": (2, 1),
        "U5": (7, 7), "X1": (5, 2), "R4": (2, 1), "R5": (2, 1),
        "U6": (8, 7), "X2": (5, 2), "R8": (2, 1),
    }
    # Simplified module placement (matching actual board layout)
    state.place("J3", 1, 14, 6, 52)
    state.place("J4", 26, 14, 6, 52)
    state.place("J2", 68, 23, 6, 34)
    state.place("J1", 93, 23, 6, 34)

    # Phase 2: place groups
    for g in c.groups():
        place_group(g, state, fp_sizes, c, cfg)

    # Phase 3: legalize
    result = legalize(state)
    assert result.ok is True

    # Verify no overlaps remain
    rects = state.all_rects()
    for i in range(len(rects)):
        for j in range(i + 1, len(rects)):
            a, b = rects[i], rects[j]
            ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
            oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
            assert ox <= 0 or oy <= 0, f"Overlap: {a.name} and {b.name}"

    # Verify all on board
    for r in rects:
        assert r.x >= 0 and r.y >= 0, f"{r.name} off board: ({r.x}, {r.y})"
        assert r.x + r.w <= cfg.width and r.y + r.h <= cfg.height, \
            f"{r.name} exceeds board: ({r.x + r.w}, {r.y + r.h})"


def test_adversarial_overcrowded_board():
    """Board too small for components — should fail gracefully."""
    state = PlacementState(20, 20, ManufacturingConstraint())
    state.place("A", 0, 0, 12, 12)
    state.place("B", 5, 5, 12, 12)
    state.place("C", 8, 8, 12, 12)
    with pytest.raises(LegalizationError):
        legalize(state, max_iterations=100)

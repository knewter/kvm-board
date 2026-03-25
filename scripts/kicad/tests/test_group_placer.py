# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for V2 group placer — uses PlacementState."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from board_config import BoardConfig
from constraints import Constraints, GroupConstraint, ManufacturingConstraint
from placer.occupied import PlacementState, PlacementError
from placer.groups import place_group

def _state(w=100, h=80):
    return PlacementState(w, h, ManufacturingConstraint(min_component_clearance=0))

def _cfg(w=100, h=80):
    return BoardConfig(width=w, height=h)

class TestPlaceGroupBasic:
    def test_vertical_group_places_all(self):
        grp = GroupConstraint(name="test", refs=["U1", "C1", "C2"], zone="center", stack="vertical", spacing=4)
        fp_sizes = {"U1": (9, 7), "C1": (2, 1), "C2": (2, 1)}
        result = place_group(grp, _state(), fp_sizes, Constraints(), _cfg())
        assert len(result) == 3
        assert set(r[0] for r in result) == {"U1", "C1", "C2"}

    def test_vertical_order_top_to_bottom(self):
        grp = GroupConstraint(name="test", refs=["A", "B", "C"], zone="center", stack="vertical", spacing=2)
        fp_sizes = {"A": (4, 4), "B": (4, 4), "C": (4, 4)}
        result = place_group(grp, _state(), fp_sizes, Constraints(), _cfg())
        ys = {r[0]: r[2] for r in result}
        assert ys["A"] < ys["B"] < ys["C"]

    def test_horizontal_order_left_to_right(self):
        grp = GroupConstraint(name="test", refs=["R1", "R2", "R3"], zone="center", stack="horizontal", spacing=3)
        fp_sizes = {"R1": (2, 1), "R2": (2, 1), "R3": (2, 1)}
        result = place_group(grp, _state(), fp_sizes, Constraints(), _cfg())
        xs = {r[0]: r[1] for r in result}
        assert xs["R1"] < xs["R2"] < xs["R3"]

    def test_components_registered_in_state(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["U1"], zone="center", stack="vertical", spacing=0)
        place_group(grp, state, {"U1": (5, 5)}, Constraints(), _cfg())
        assert state.get("U1") is not None

    def test_avoids_existing_occupied(self):
        state = _state()
        state.place("blocker", 40, 30, 20, 20)
        grp = GroupConstraint(name="test", refs=["U1"], zone="center", stack="vertical", spacing=0)
        result = place_group(grp, state, {"U1": (5, 5)}, Constraints(), _cfg())
        u1 = state.get("U1")
        assert (u1.x >= 60 or u1.x + u1.w <= 40 or u1.y >= 50 or u1.y + u1.h <= 30)

class TestPlaceGroupFailure:
    def test_raises_placement_error_when_no_space(self):
        # Fill board completely so find_placement_position returns None
        state = _state(w=10, h=10)
        state.place("full", 0, 0, 10, 10)
        grp = GroupConstraint(name="big", refs=["U1"], zone="center", stack="vertical", spacing=0)
        with pytest.raises(PlacementError, match="big"):
            place_group(grp, state, {"U1": (5, 5)}, Constraints(), _cfg(10, 10))

class TestPlaceGroupRotation:
    def test_unconstrained_picks_best_fit(self):
        state = _state()
        state.place("left", 0, 0, 46, 80)
        state.place("right", 54, 0, 46, 80)
        # 8mm wide slot. Components 10x3 won't fit at 0° but 3x10 fits at 90°
        grp = GroupConstraint(name="test", refs=["R1", "R2"], zone="center", stack="vertical", spacing=2, orientation=None)
        result = place_group(grp, state, {"R1": (10, 3), "R2": (10, 3)}, Constraints(), _cfg())
        assert len(result) == 2

    def test_fixed_orientation_no_rotation(self):
        grp = GroupConstraint(name="test", refs=["R1"], zone="center", stack="vertical", spacing=0, orientation="fixed")
        result = place_group(grp, _state(), {"R1": (5, 3)}, Constraints(), _cfg())
        assert result[0][3] == 0

class TestPlaceGroupPreferredRegion:
    def test_prefers_specified_zone(self):
        state = _state()
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
        state.place("J10", 0, 0, 2, 50)
        state.place("J11", 25, 0, 2, 50)
        grp = GroupConstraint(name="caps", refs=["C1"], zone="under_module:ESP32", stack="vertical", spacing=0)
        result = place_group(grp, state, {"C1": (2, 1)}, c, _cfg())
        assert 2 <= result[0][1] <= 25


from placer.near import place_near

class TestNearPlacerV2:
    def test_near_finds_position(self):
        state = _state()
        pos = place_near((50, 35), (2, 1), 3.0, state)
        assert pos is not None

    def test_near_target_exact_when_free(self):
        state = _state()
        pos = place_near((20, 20), (2, 2), 5.0, state)
        assert pos is not None
        dist = ((pos[0] - 20) ** 2 + (pos[1] - 20) ** 2) ** 0.5
        assert dist <= 5.0

    def test_near_avoids_occupied(self):
        state = _state()
        state.place("blocker", 49, 34, 4, 4)
        pos = place_near((50, 35), (2, 1), 5.0, state)
        assert pos is not None
        px, py = pos[0] - 1, pos[1] - 0.5
        assert px + 2 <= 49 or px >= 53 or py + 1 <= 34 or py >= 38

    def test_near_returns_none_when_impossible(self):
        state = _state(w=20, h=20)
        state.place("full", 0, 0, 20, 20)
        pos = place_near((10, 10), (2, 2), 0.5, state)
        assert pos is None

    def test_near_height_clearance(self):
        state = _state()
        state.place("roof", 45, 30, 10, 10, max_height=3.0)
        pos = place_near((50, 35), (2, 1), 3.0, state, component_height=1.0)
        assert pos is not None


def test_two_groups_spread_apart():
    """Two groups placed sequentially should not land on top of each other."""
    from board_config import BoardConfig
    state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=1.0))
    fp_sizes = {"A": (5, 3), "B": (5, 3), "C": (5, 3), "D": (5, 3)}
    board = BoardConfig(width=100, height=80)
    constraints = Constraints()

    from constraints import GroupConstraint
    g1 = GroupConstraint(name="g1", refs=["A", "B"], zone="center", stack="vertical")
    g2 = GroupConstraint(name="g2", refs=["C", "D"], zone="center", stack="vertical")

    r1 = place_group(g1, state, fp_sizes, constraints, board)
    r2 = place_group(g2, state, fp_sizes, constraints, board)

    # Groups should not overlap
    for _, cx1, cy1, _ in r1:
        for _, cx2, cy2, _ in r2:
            dist = ((cx1 - cx2)**2 + (cy1 - cy2)**2)**0.5
            assert dist > 5  # meaningfully apart

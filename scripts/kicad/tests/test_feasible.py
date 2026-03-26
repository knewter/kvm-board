import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.feasible import find_placement_position


class TestFindPlacementPosition:
    def test_empty_board_returns_center(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is not None
        x, y = pos
        assert 30 < x < 70
        assert 20 < y < 60

    def test_avoids_occupied(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=2.0, min_edge_clearance=0))
        state.place("blocker", 40, 30, 20, 20)
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is not None
        x, y = pos
        bx, by, bw, bh = 38, 28, 24, 24  # blocker inflated by clearance
        assert x + 5 <= bx or x - 5 >= bx + bw or y + 5 <= by or y - 5 >= by + bh

    def test_respects_exclusion_zones(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        exclusions = [{"x1": 60, "y1": 60, "x2": 100, "y2": 80}]
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0, exclusions=exclusions)
        assert pos is not None
        x, y = pos
        assert not (x - 5 >= 60 and y - 5 >= 60)

    def test_prefers_zone_hint(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0, zone_hint=(0, 0, 50, 80))
        assert pos is not None
        x, y = pos
        assert x < 50

    def test_falls_back_when_zone_hint_full(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        state.place("blocker", 0, 0, 50, 80)
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0, zone_hint=(0, 0, 50, 80))
        assert pos is not None
        x, y = pos
        assert x >= 50

    def test_returns_none_when_no_space(self):
        state = PlacementState(20, 20, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        state.place("full", 0, 0, 20, 20)
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is None

    def test_spreads_across_board(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=1.0, min_edge_clearance=0))
        pos1 = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos1 is not None
        state.place("first", pos1[0] - 5, pos1[1] - 5, 10, 10)
        pos2 = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos2 is not None
        dist = ((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)**0.5
        assert dist > 5

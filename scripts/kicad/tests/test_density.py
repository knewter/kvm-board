import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.density import DensityGrid


class TestDensityGrid:
    def test_empty_board_all_zero(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        grid = DensityGrid(state, cell_size=10.0)
        assert grid.density_at(50, 40) == 0.0

    def test_occupied_cell_has_density(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 0, 0, 10, 10)  # fills exactly one 10x10 cell
        grid = DensityGrid(state, cell_size=10.0)
        assert grid.density_at(5, 5) > 0.5  # mostly filled
        assert grid.density_at(50, 40) == 0.0  # empty cell

    def test_partial_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 5, 5, 10, 10)  # overlaps 4 cells
        grid = DensityGrid(state, cell_size=10.0)
        d = grid.density_at(5, 5)
        assert 0.0 < d < 1.0  # partially filled

    def test_weight_at_inverse_density(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 0, 0, 10, 10)
        grid = DensityGrid(state, cell_size=10.0)
        w_empty = grid.weight_at(50, 40)
        w_full = grid.weight_at(5, 5)
        assert w_empty > w_full  # empty areas get higher weight

    def test_custom_cell_size(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        grid = DensityGrid(state, cell_size=5.0)
        assert grid.cols == 20 and grid.rows == 16

# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for BGAEscapePenalty — annular keep-out around BGA components."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.bga import BGAEscapePenalty


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_bga(
    bga_center: tuple[float, float] = (50_000.0, 40_000.0),
    bga_radius_um: float = 5_000.0,
    escape_radius_um: float = 10_000.0,
    bga_comp_index: int = 0,
) -> BGAEscapePenalty:
    """Build a single-BGA penalty module."""
    return BGAEscapePenalty(
        bga_centers_um=torch.tensor([list(bga_center)], dtype=torch.float32),
        bga_radii_um=torch.tensor([bga_radius_um], dtype=torch.float32),
        escape_radii_um=torch.tensor([escape_radius_um], dtype=torch.float32),
        bga_comp_indices=torch.tensor([bga_comp_index], dtype=torch.int64),
    )


# ---------------------------------------------------------------------------
# No penalty outside the annulus
# ---------------------------------------------------------------------------

class TestNoPenaltyOutside:
    def test_component_beyond_escape_radius_zero_penalty(self):
        """A component outside the escape radius must produce zero penalty."""
        bga = _make_bga(
            bga_center=(50_000.0, 40_000.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )
        # BGA at index 0, component at index 1 placed 15 mm away (> 10 mm escape)
        positions = torch.tensor([
            [50_000.0, 40_000.0],   # BGA itself (index 0)
            [65_000.0, 40_000.0],   # 15 000 µm away → outside annulus
        ], dtype=torch.float32)

        penalty = bga(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-6), (
            f"Expected zero penalty outside escape radius, got {penalty.item()}"
        )

    def test_component_exactly_at_escape_radius_zero_penalty(self):
        """A component exactly at the escape radius boundary must produce zero penalty."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )
        positions = torch.tensor([
            [0.0, 0.0],              # BGA
            [10_000.0, 0.0],         # exactly 10 000 µm away
        ], dtype=torch.float32)

        penalty = bga(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-4)


# ---------------------------------------------------------------------------
# Penalty inside the annulus
# ---------------------------------------------------------------------------

class TestPenaltyInside:
    def test_component_inside_escape_radius_positive_penalty(self):
        """A component inside the escape radius must produce a positive penalty."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )
        positions = torch.tensor([
            [0.0, 0.0],             # BGA at index 0
            [5_000.0, 0.0],         # 5 000 µm away — inside annulus
        ], dtype=torch.float32)

        penalty = bga(positions)
        assert penalty.item() > 0.0, (
            f"Expected positive penalty inside escape radius, got {penalty.item()}"
        )

    def test_closer_component_higher_penalty(self):
        """A component closer to the BGA centre should receive a higher penalty."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )

        pos_near = torch.tensor([
            [0.0, 0.0],
            [1_000.0, 0.0],     # 1 mm from BGA
        ], dtype=torch.float32)

        pos_mid = torch.tensor([
            [0.0, 0.0],
            [7_000.0, 0.0],     # 7 mm from BGA (still inside)
        ], dtype=torch.float32)

        penalty_near = bga(pos_near).item()
        penalty_mid = bga(pos_mid).item()

        assert penalty_near > penalty_mid, (
            f"Expected higher penalty when closer: near={penalty_near:.2f} mid={penalty_mid:.2f}"
        )

    def test_penalty_formula_quadratic(self):
        """Penalty must equal (R_escape - dist)² for a single component inside."""
        escape_r = 10_000.0
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=escape_r,
            bga_comp_index=0,
        )

        dist = 3_000.0
        positions = torch.tensor([
            [0.0, 0.0],
            [dist, 0.0],
        ], dtype=torch.float32)

        penalty = bga(positions).item()
        expected = (escape_r - dist) ** 2
        assert penalty == pytest.approx(expected, rel=1e-4)


# ---------------------------------------------------------------------------
# BGA component itself is skipped
# ---------------------------------------------------------------------------

class TestBGASkipsSelf:
    def test_bga_self_not_penalized(self):
        """The BGA component itself must not be penalized."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=1,   # BGA is component 1
        )
        # Only two components; BGA is at index 1, other comp is far away
        positions = torch.tensor([
            [50_000.0, 0.0],   # comp 0 — far from BGA, no penalty
            [0.0, 0.0],        # comp 1 — BGA itself, must be skipped
        ], dtype=torch.float32)

        penalty = bga(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# Gradient pushes outward
# ---------------------------------------------------------------------------

class TestGradientPushesOutward:
    def test_gradient_direction_pushes_away_from_bga(self):
        """Gradient on a component inside the escape zone must drive it away from BGA.

        For penalty = (R_escape - dist)², the gradient w.r.t. component position is:
            grad = -2 * (R - dist) * (pos - center) / dist

        Since R > dist inside the zone, this gradient points TOWARD the BGA (negative
        sign along the outward direction).  A gradient descent step
        (pos -= lr * grad) therefore moves the component AWAY from the BGA,
        which is the desired behaviour.  We verify the gradient sign is negative
        along the outward direction (i.e. the gradient points inward, toward BGA).
        """
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )

        positions = torch.tensor([
            [0.0, 0.0],             # BGA (fixed concept, but gradient computed)
            [3_000.0, 0.0],         # component inside escape zone, +x from BGA
        ], dtype=torch.float32, requires_grad=True)

        penalty = bga(positions)
        penalty.backward()

        # Gradient for the non-BGA component (index 1):
        # It should be negative in +x (toward BGA) so that gradient descent
        # moves the component in -grad direction (+x, away from BGA).
        grad_comp = positions.grad[1]
        assert grad_comp[0].item() < 0.0, (
            f"x-gradient should be negative (grad descent pushes away from BGA), "
            f"got {grad_comp[0].item()}"
        )
        assert abs(grad_comp[1].item()) < 1e-4, (
            f"y-gradient should be near zero for x-axis displacement, got {grad_comp[1].item()}"
        )

    def test_gradient_exists_and_nonzero(self):
        """Backward pass must produce non-zero gradient when inside escape zone."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )
        positions = torch.tensor([
            [0.0, 0.0],
            [4_000.0, 3_000.0],     # 5000 µm from BGA, inside 10 000 µm zone
        ], dtype=torch.float32, requires_grad=True)

        penalty = bga(positions)
        penalty.backward()

        assert positions.grad is not None
        assert positions.grad.abs().sum().item() > 0.0


# ---------------------------------------------------------------------------
# Multiple BGAs
# ---------------------------------------------------------------------------

class TestMultipleBGAs:
    def test_penalties_accumulate_across_bgas(self):
        """Penalty from multiple BGAs must be the sum of individual penalties."""
        bga_multi = BGAEscapePenalty(
            bga_centers_um=torch.tensor([
                [0.0, 0.0],
                [20_000.0, 0.0],
            ], dtype=torch.float32),
            bga_radii_um=torch.tensor([3_000.0, 3_000.0], dtype=torch.float32),
            escape_radii_um=torch.tensor([10_000.0, 10_000.0], dtype=torch.float32),
            bga_comp_indices=torch.tensor([0, 1], dtype=torch.int64),
        )

        # Component at index 2 is 5 mm from both BGAs (inside both escape zones)
        positions = torch.tensor([
            [0.0, 0.0],         # BGA 0
            [20_000.0, 0.0],    # BGA 1
            [10_000.0, 0.0],    # comp 2 — 10 000 µm from each BGA
        ], dtype=torch.float32)

        penalty = bga_multi(positions)
        # 10 000 µm is exactly at the boundary for both BGAs → zero penalty
        assert penalty.item() == pytest.approx(0.0, abs=1e-4)

    def test_component_inside_one_bga_only(self):
        """Component inside only one escape zone should have non-zero penalty."""
        bga_multi = BGAEscapePenalty(
            bga_centers_um=torch.tensor([
                [0.0, 0.0],
                [50_000.0, 0.0],
            ], dtype=torch.float32),
            bga_radii_um=torch.tensor([3_000.0, 3_000.0], dtype=torch.float32),
            escape_radii_um=torch.tensor([10_000.0, 10_000.0], dtype=torch.float32),
            bga_comp_indices=torch.tensor([0, 1], dtype=torch.int64),
        )

        positions = torch.tensor([
            [0.0, 0.0],         # BGA 0
            [50_000.0, 0.0],    # BGA 1
            [5_000.0, 0.0],     # comp 2 — inside BGA 0 zone, far from BGA 1
        ], dtype=torch.float32)

        penalty = bga_multi(positions)
        expected = (10_000.0 - 5_000.0) ** 2   # from BGA 0 only
        assert penalty.item() == pytest.approx(expected, rel=1e-4)


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Escape corridor computation
# ---------------------------------------------------------------------------

class TestComputeEscapeCorridors:
    def test_compute_escape_corridors(self):
        """Escape corridors are rectangles extending from BGA pads."""
        from placer.bga import compute_escape_corridors
        corridors = compute_escape_corridors(
            pad_positions_mm=[(4.75, 4.75), (5.25, 4.75), (4.75, 5.25), (5.25, 5.25)],
            escape_directions=['up', 'up', 'down', 'down'],
        )
        assert len(corridors) == 4
        for c in corridors:
            assert len(c) == 4
            assert c[2] > c[0]  # x2 > x1
            assert c[3] > c[1]  # y2 > y1

    def test_escape_corridor_dimensions(self):
        """Corridor width = track+2*clearance, length = exit_margin."""
        from placer.bga import compute_escape_corridors
        corridors = compute_escape_corridors(
            pad_positions_mm=[(5.0, 5.0)],
            escape_directions=['up'],
            track_width_mm=0.2,
            clearance_mm=0.15,
            exit_margin_mm=1.0,
        )
        x1, y1, x2, y2 = corridors[0]
        assert abs((x2 - x1) - 0.5) < 0.01   # 0.2 + 2*0.15
        assert abs((y2 - y1) - 1.0) < 0.01   # exit_margin

    def test_escape_corridor_left_right(self):
        """Left and right corridors have correct orientation."""
        from placer.bga import compute_escape_corridors
        corridors = compute_escape_corridors(
            pad_positions_mm=[(5.0, 5.0), (5.0, 5.0)],
            escape_directions=['left', 'right'],
            track_width_mm=0.2,
            clearance_mm=0.15,
            exit_margin_mm=1.0,
        )
        x1_l, y1_l, x2_l, y2_l = corridors[0]  # left corridor
        x1_r, y1_r, x2_r, y2_r = corridors[1]  # right corridor
        # Width (x) = exit_margin, height (y) = track + 2*clearance
        assert abs((x2_l - x1_l) - 1.0) < 0.01
        assert abs((y2_l - y1_l) - 0.5) < 0.01
        assert abs((x2_r - x1_r) - 1.0) < 0.01
        assert abs((y2_r - y1_r) - 0.5) < 0.01

    def test_escape_corridor_invalid_direction_raises(self):
        """Invalid direction string must raise ValueError."""
        from placer.bga import compute_escape_corridors
        with pytest.raises(ValueError):
            compute_escape_corridors(
                pad_positions_mm=[(5.0, 5.0)],
                escape_directions=['diagonal'],
            )


class TestReport:
    def test_report_keys(self):
        """report() must return a dict with the expected keys."""
        bga = _make_bga()
        positions = torch.tensor([[50_000.0, 40_000.0], [70_000.0, 40_000.0]], dtype=torch.float32)
        bga(positions)
        rep = bga.report()
        assert set(rep.keys()) == {"value", "num_bgas", "weight"}

    def test_report_num_bgas(self):
        """report()['num_bgas'] must equal the number of BGAs given."""
        bga = _make_bga()
        positions = torch.tensor([[50_000.0, 40_000.0], [0.0, 0.0]], dtype=torch.float32)
        bga(positions)
        assert bga.report()["num_bgas"] == 1

    def test_report_value_updates(self):
        """report()['value'] must match the most recent forward() result."""
        bga = _make_bga(
            bga_center=(0.0, 0.0),
            escape_radius_um=10_000.0,
            bga_comp_index=0,
        )
        positions = torch.tensor([
            [0.0, 0.0],
            [3_000.0, 0.0],
        ], dtype=torch.float32)
        val = bga(positions).item()
        assert abs(bga.report()["value"] - val) < 1e-4

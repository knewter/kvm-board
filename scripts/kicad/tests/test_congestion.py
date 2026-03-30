# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for RUDYEstimator — per-bin routing demand from net bounding boxes."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.congestion import RUDYEstimator


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_estimator(
    board_w_mm: float = 100.0,
    board_h_mm: float = 80.0,
    bin_size_mm: float = 5.0,
    num_routing_layers: int = 2,
    track_pitch_um: float = 350.0,
) -> RUDYEstimator:
    return RUDYEstimator(
        board_w_um=board_w_mm * 1_000.0,
        board_h_um=board_h_mm * 1_000.0,
        bin_size_mm=bin_size_mm,
        num_routing_layers=num_routing_layers,
        track_pitch_um=track_pitch_um,
    )


# ---------------------------------------------------------------------------
# Shape tests
# ---------------------------------------------------------------------------

class TestDemandShape:
    def test_demand_map_shape(self):
        """compute_demand() must return (num_bins_y, num_bins_x) tensor."""
        est = _make_estimator(board_w_mm=100.0, board_h_mm=80.0, bin_size_mm=5.0)
        # 100/5=20 bins wide, 80/5=16 bins tall
        net_bboxes = torch.tensor([[0.0, 0.0, 10_000.0, 10_000.0]], dtype=torch.float32)
        demand = est.compute_demand(net_bboxes)
        assert demand.shape == (est.num_bins_y, est.num_bins_x), (
            f"Expected shape ({est.num_bins_y}, {est.num_bins_x}), got {demand.shape}"
        )

    def test_grid_dimensions_match_constructor(self):
        """Grid dimensions must be ceil(board_dim / bin_size)."""
        import math
        board_w_mm, board_h_mm, bin_size_mm = 100.0, 80.0, 5.0
        est = _make_estimator(board_w_mm=board_w_mm, board_h_mm=board_h_mm, bin_size_mm=bin_size_mm)
        expected_x = math.ceil((board_w_mm * 1_000.0) / (bin_size_mm * 1_000.0))
        expected_y = math.ceil((board_h_mm * 1_000.0) / (bin_size_mm * 1_000.0))
        assert est.num_bins_x == expected_x
        assert est.num_bins_y == expected_y

    def test_congestion_ratio_same_shape_as_demand(self):
        """congestion_ratio() must return the same shape as its input."""
        est = _make_estimator()
        net_bboxes = torch.tensor([[0.0, 0.0, 20_000.0, 20_000.0]], dtype=torch.float32)
        demand = est.compute_demand(net_bboxes)
        ratio = est.congestion_ratio(demand)
        assert ratio.shape == demand.shape


# ---------------------------------------------------------------------------
# Empty nets → zero demand
# ---------------------------------------------------------------------------

class TestEmptyNets:
    def test_empty_nets_zero_demand(self):
        """No nets should produce an all-zero demand map."""
        est = _make_estimator()
        net_bboxes = torch.zeros(0, 4, dtype=torch.float32)
        demand = est.compute_demand(net_bboxes)
        assert demand.shape == (est.num_bins_y, est.num_bins_x)
        assert demand.sum().item() == pytest.approx(0.0)

    def test_empty_nets_zero_congestion(self):
        """Zero demand should produce zero congestion ratio."""
        est = _make_estimator()
        demand = torch.zeros(est.num_bins_y, est.num_bins_x, dtype=torch.float32)
        ratio = est.congestion_ratio(demand)
        assert ratio.sum().item() == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# Congestion > 1.0 for 20 nets in small area
# ---------------------------------------------------------------------------

class TestHighCongestion:
    def test_congestion_exceeds_one_for_dense_nets(self):
        """20 nets all with tiny bounding boxes in a small area must push congestion > 1.

        Scenario: use a very small bin (0.1 mm) and tight track pitch (100 µm) so
        supply is modest, and pack 20 nets each spanning exactly that one bin.

        supply_per_bin = (100 µm * 2 layers * 2 directions) / 100 µm = 4.0

        Each net has bbox ~100µm × 100µm → density = 1/(100*100) = 1e-4 µm⁻².
        demand per bin per net ≈ 1e-4 (splatted over that 1 bin).
        20 nets → demand ≈ 20 × 1e-4 = 0.002 … still small.

        Alternative: use a 1-mm bin, tight pitch 100 µm → supply = 1000*4/100 = 40.
        We need demand > 40 in one bin.  Use 20 nets with bbox 10µm×10µm → each
        contributes 1/(10*10)=0.01 µm⁻² → 20*0.01=0.2.  Still not enough.

        Correct approach: use a very large bin (5mm=5000µm) with
        coarse track_pitch_um so supply is small:
            supply = 5000 * 2 * 2 / 5000 = 4.0
        20 nets with bbox 10µm × 10µm, density = 1/(10*10) = 0.01 µm⁻².
        demand = 20 * 0.01 = 0.2 — still not > 4.

        Right approach: nets whose bboxes are tiny relative to 1 µm² so density is huge.
        Use 20 nets with bbox 1µm × 1µm → density = 1.0 µm⁻² each.
        20 nets → demand = 20.0 in the one overlapping bin.
        supply = 5000 * 2 * 2 / 5000 = 4.0  →  ratio = 20/4 = 5.0 > 1.
        """
        est = RUDYEstimator(
            board_w_um=100_000.0,
            board_h_um=80_000.0,
            bin_size_mm=5.0,               # 5000 µm bins
            num_routing_layers=2,
            track_pitch_um=5_000.0,        # coarse pitch → supply = 5000*4/5000 = 4.0
        )

        # 20 nets with 1µm × 1µm bboxes all inside the first bin
        bboxes = torch.zeros(20, 4, dtype=torch.float32)
        bboxes[:, 0] = 100.0   # x_min
        bboxes[:, 1] = 100.0   # y_min
        bboxes[:, 2] = 101.0   # x_max  (1 µm wide)
        bboxes[:, 3] = 101.0   # y_max  (1 µm tall)

        demand = est.compute_demand(bboxes)
        ratio = est.congestion_ratio(demand)

        assert float(ratio.max()) > 1.0, (
            f"Expected congestion > 1.0 for 20 dense nets, got max={float(ratio.max()):.4f}"
        )

    def test_well_spread_nets_low_congestion(self):
        """Nets spread uniformly across the board should have low peak congestion."""
        est = _make_estimator(
            board_w_mm=100.0,
            board_h_mm=80.0,
            bin_size_mm=5.0,
        )
        # 4 large nets covering the whole board → low demand per bin
        bboxes = torch.tensor([
            [0.0, 0.0, 100_000.0, 80_000.0],
            [0.0, 0.0, 100_000.0, 80_000.0],
            [0.0, 0.0, 100_000.0, 80_000.0],
            [0.0, 0.0, 100_000.0, 80_000.0],
        ], dtype=torch.float32)

        demand = est.compute_demand(bboxes)
        ratio = est.congestion_ratio(demand)
        # 4 nets each with density 1/(100000*80000) = 1.25e-10 µm⁻²
        # demand per bin << supply → ratio << 1
        assert float(ratio.max()) < 1.0, (
            f"Expected congestion < 1.0 for large spread-out nets, got {float(ratio.max()):.6f}"
        )


# ---------------------------------------------------------------------------
# Demand correctness
# ---------------------------------------------------------------------------

class TestDemandCorrectness:
    def test_demand_only_in_bbox_region(self):
        """Demand must be non-zero only in bins that overlap the bounding box."""
        est = _make_estimator(board_w_mm=100.0, board_h_mm=80.0, bin_size_mm=5.0)
        # One net covering bins (col=0, row=0) only → first 5mm × 5mm square
        net_bboxes = torch.tensor([[100.0, 100.0, 4_900.0, 4_900.0]], dtype=torch.float32)
        demand = est.compute_demand(net_bboxes)

        # The bin at [0, 0] should be non-zero
        assert demand[0, 0].item() > 0.0

        # Bins far from the bbox should be zero
        assert demand[10, 10].item() == pytest.approx(0.0)

    def test_demand_scales_with_density(self):
        """A small bbox net should contribute higher demand per bin than a large bbox net."""
        est = _make_estimator(board_w_mm=100.0, board_h_mm=80.0, bin_size_mm=5.0)

        small_bbox = torch.tensor([[100.0, 100.0, 4_900.0, 4_900.0]], dtype=torch.float32)
        large_bbox = torch.tensor([[0.0, 0.0, 50_000.0, 40_000.0]], dtype=torch.float32)

        demand_small = est.compute_demand(small_bbox)
        demand_large = est.compute_demand(large_bbox)

        # Peak demand in center bin for small bbox should exceed large bbox
        assert demand_small[0, 0].item() > demand_large[0, 0].item()


# ---------------------------------------------------------------------------
# Supply calculation
# ---------------------------------------------------------------------------

class TestSupplyCalculation:
    def test_supply_formula(self):
        """supply_per_bin = (bin_size_um * num_layers * 2) / track_pitch_um."""
        bin_size_mm = 5.0
        num_layers = 2
        track_pitch = 350.0
        est = RUDYEstimator(
            board_w_um=100_000.0,
            board_h_um=80_000.0,
            bin_size_mm=bin_size_mm,
            num_routing_layers=num_layers,
            track_pitch_um=track_pitch,
        )
        expected = (bin_size_mm * 1_000.0 * num_layers * 2) / track_pitch
        assert est.supply_per_bin == pytest.approx(expected)


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------

class TestReport:
    def test_report_keys(self):
        """report() must return a dict with expected keys."""
        est = _make_estimator()
        net_bboxes = torch.tensor([[0.0, 0.0, 10_000.0, 10_000.0]], dtype=torch.float32)
        demand = est.compute_demand(net_bboxes)
        rep = est.report(demand)

        expected_keys = {
            "max_congestion", "mean_congestion", "congested_bins",
            "total_bins", "supply_per_bin", "grid_shape",
        }
        assert set(rep.keys()) == expected_keys

    def test_report_grid_shape(self):
        """report()['grid_shape'] must equal (num_bins_y, num_bins_x)."""
        est = _make_estimator()
        demand = torch.zeros(est.num_bins_y, est.num_bins_x)
        rep = est.report(demand)
        assert rep["grid_shape"] == (est.num_bins_y, est.num_bins_x)


# ---------------------------------------------------------------------------
# Zone supply mask
# ---------------------------------------------------------------------------

class TestZoneSupplyMask:
    def test_zone_supply_mask_reduces_supply(self):
        """A zone pad at (5mm, 5mm) must reduce the mask at that bin; far bins unaffected."""
        # Board 100×80mm, 5mm bins → 20×16 grid
        est = _make_estimator(board_w_mm=100.0, board_h_mm=80.0, bin_size_mm=5.0)

        # Zone pad centred at 5mm, 5mm with 2mm radius — sits inside bin (col=1, row=1)
        zone_pads = [{"x_um": 5_000.0, "y_um": 5_000.0, "radius_um": 2_000.0}]
        est.set_zone_supply_mask(zone_pads)

        assert hasattr(est, "zone_supply_mask"), "zone_supply_mask attribute must exist"
        assert est.zone_supply_mask.shape == (est.num_bins_y, est.num_bins_x)

        # Bin that contains the pad centre (col=1, row=1 for a 5mm bin at 5mm)
        affected_value = est.zone_supply_mask[1, 1].item()
        assert affected_value < 1.0, (
            f"Bin at pad location should have reduced supply, got {affected_value}"
        )

        # Bin far from the pad (col=15, row=10) should be untouched
        far_value = est.zone_supply_mask[10, 15].item()
        assert far_value == pytest.approx(1.0), (
            f"Bin far from zone pad should have mask=1.0, got {far_value}"
        )

    def test_zone_supply_mask_clamps(self):
        """Packing a small board with many overlapping zone pads must not drive mask below 0.1."""
        # Very small board: 10×10mm, 2mm bins → 5×5 grid
        est = RUDYEstimator(
            board_w_um=10_000.0,
            board_h_um=10_000.0,
            bin_size_mm=2.0,
            num_routing_layers=2,
            track_pitch_um=350.0,
        )

        # Place 20 zone pads with large radii all clustered at the centre
        zone_pads = [
            {"x_um": 5_000.0, "y_um": 5_000.0, "radius_um": 3_000.0}
            for _ in range(20)
        ]
        est.set_zone_supply_mask(zone_pads, zone_clearance_factor=2.0)

        min_val = float(est.zone_supply_mask.min())
        assert min_val >= 0.1, (
            f"zone_supply_mask must never go below 0.1, got min={min_val}"
        )

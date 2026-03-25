# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for region resolution — replaces zone computation."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from board_config import BoardConfig
from constraints import Constraints, ManufacturingConstraint
from placer.occupied import PlacementState
from placer.regions import resolve_region, resolve_exclusions

def _cfg():
    return BoardConfig()

def _state(cfg=None):
    if cfg is None:
        cfg = _cfg()
    return PlacementState(cfg.width, cfg.height, ManufacturingConstraint())

class TestResolveRegionTopStrip:
    def test_top_strip(self):
        cfg = _cfg()
        r = resolve_region("top_strip", _state(cfg), Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert y == 0 and h == pytest.approx(cfg.height * 0.25) and w == pytest.approx(cfg.width)
    def test_bottom_strip(self):
        cfg = _cfg()
        r = resolve_region("bottom_strip", _state(cfg), Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert y == pytest.approx(cfg.height * 0.75) and h == pytest.approx(cfg.height * 0.25)

class TestResolveRegionCenter:
    def test_center_no_modules_full_board(self):
        cfg = _cfg()
        r = resolve_region("center", _state(cfg), Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert x == 0 and y == 0
        assert w == pytest.approx(cfg.width) and h == pytest.approx(cfg.height)
    def test_center_with_two_modules(self):
        cfg = _cfg()
        c = (Constraints()
             .module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
             .module("DuoS", headers=["J20", "J21"], spacing=30, edge="right"))
        state = _state(cfg)
        state.place("J10", 0, 0, 2, 50)
        state.place("J11", 25, 0, 2, 50)
        state.place("J21", cfg.width - 32, 0, 2, 50)
        state.place("J20", cfg.width - 2, 0, 2, 50)
        r = resolve_region("center", state, c, cfg)
        assert r is not None
        x, y, w, h = r
        assert x == pytest.approx(27)
        assert x + w == pytest.approx(cfg.width - 32)

class TestResolveRegionUnderModule:
    def test_under_module_left(self):
        cfg = _cfg()
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
        state = _state(cfg)
        state.place("J10", 0, 0, 2, 50)
        state.place("J11", 25, 0, 2, 50)
        r = resolve_region("under_module:ESP32", state, c, cfg)
        assert r is not None
        x, y, w, h = r
        assert x == pytest.approx(2) and x + w == pytest.approx(25)
    def test_unknown_module_returns_none(self):
        cfg = _cfg()
        assert resolve_region("under_module:NOPE", _state(cfg), Constraints(), cfg) is None

class TestResolveRegionCustomName:
    def test_named_occupied_rect(self):
        cfg = _cfg()
        state = _state(cfg)
        state.place("my_zone", 10, 20, 30, 40)
        assert resolve_region("my_zone", state, Constraints(), cfg) == (10, 20, 30, 40)
    def test_unknown_name_returns_none(self):
        cfg = _cfg()
        assert resolve_region("no_such_zone", _state(cfg), Constraints(), cfg) is None

class TestResolveExclusions:
    def test_corner_bottom_right(self):
        cfg = _cfg()
        c = Constraints().exclude("cart", corner="bottom_right", width=30, height=22, margin=1.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        assert len(result) == 1
        ez = result[0]
        assert ez.name == "cart"
        assert ez.x2 == pytest.approx(cfg.width - 1.0)
        assert ez.y2 == pytest.approx(cfg.height - 1.0)
        assert ez.x2 - ez.x1 == pytest.approx(30)
        assert ez.y2 - ez.y1 == pytest.approx(22)
    def test_corner_top_left(self):
        cfg = _cfg()
        c = Constraints().exclude("logo", corner="top_left", width=15, height=10, margin=2.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        ez = result[0]
        assert ez.x1 == pytest.approx(2.0) and ez.y1 == pytest.approx(2.0)
        assert ez.x2 - ez.x1 == pytest.approx(15)
    def test_edge_top(self):
        cfg = _cfg()
        c = Constraints().exclude("top_clear", edge="top", depth=5.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        ez = result[0]
        assert ez.x1 == 0 and ez.y1 == 0
        assert ez.x2 == pytest.approx(cfg.width) and ez.y2 == pytest.approx(5.0)
    def test_around_ref(self):
        cfg = _cfg()
        c = Constraints().exclude("usb_clear", around="J3", width=14, height=6, margin=5.0)
        placed = {"J3": (50.0, 40.0)}
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, placed)
        ez = result[0]
        assert ez.x1 == pytest.approx(50.0 - 14/2 - 5.0)
        assert ez.y1 == pytest.approx(40.0 - 6/2 - 5.0)
        assert ez.x2 == pytest.approx(50.0 + 14/2 + 5.0)
        assert ez.y2 == pytest.approx(40.0 + 6/2 + 5.0)
    def test_around_ref_no_size_uses_margin_only(self):
        cfg = _cfg()
        c = Constraints().exclude("point_clear", around="J3", margin=5.0)
        placed = {"J3": (50.0, 40.0)}
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, placed)
        ez = result[0]
        assert ez.x1 == pytest.approx(45.0) and ez.y1 == pytest.approx(35.0)
        assert ez.x2 == pytest.approx(55.0) and ez.y2 == pytest.approx(45.0)
    def test_around_unplaced_ref_raises(self):
        cfg = _cfg()
        c = Constraints().exclude("bad", around="J99", margin=5.0)
        with pytest.raises(ValueError, match="J99"):
            resolve_exclusions(list(c.anchored_exclusions()), cfg, {})

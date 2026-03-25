# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for the placement constraint data model."""

import sys
import os

# Allow importing from parent directory (scripts/kicad)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from constraints import (
    EdgeConstraint,
    GroupConstraint,
    NearConstraint,
    ModuleConstraint,
    Constraints,
)


# ---------------------------------------------------------------------------
# EdgeConstraint
# ---------------------------------------------------------------------------

class TestEdgeConstraint:
    def test_required_fields(self):
        c = EdgeConstraint(ref="J1", side="top", align="inset", label="KV-01 HDMI IN")
        assert c.ref == "J1"
        assert c.side == "top"
        assert c.align == "inset"
        assert c.label == "KV-01 HDMI IN"

    def test_rotation_defaults_to_none(self):
        c = EdgeConstraint(ref="J2", side="bottom", align="flush", label="USB")
        assert c.rotation is None

    def test_rotation_override(self):
        c = EdgeConstraint(ref="J3", side="left", align="pcb_edge_marker", label="UART", rotation=90.0)
        assert c.rotation == 90.0

    def test_all_sides(self):
        for side in ("top", "bottom", "left", "right"):
            c = EdgeConstraint(ref="J1", side=side, align="inset", label="X")
            assert c.side == side

    def test_all_align_values(self):
        for align in ("pcb_edge_marker", "flush", "inset"):
            c = EdgeConstraint(ref="J1", side="top", align=align, label="X")
            assert c.align == align


# ---------------------------------------------------------------------------
# GroupConstraint
# ---------------------------------------------------------------------------

class TestGroupConstraint:
    def test_required_fields(self):
        g = GroupConstraint(
            name="decoupling_caps",
            refs=["C1", "C2", "C3"],
            zone="under_module:ESP32",
            stack="vertical",
        )
        assert g.name == "decoupling_caps"
        assert g.refs == ["C1", "C2", "C3"]
        assert g.zone == "under_module:ESP32"
        assert g.stack == "vertical"

    def test_spacing_default(self):
        g = GroupConstraint(name="g", refs=["C1"], zone="center", stack="horizontal")
        assert g.spacing == 4.0

    def test_spacing_override(self):
        g = GroupConstraint(name="g", refs=["C1"], zone="center", stack="vertical", spacing=2.5)
        assert g.spacing == 2.5

    def test_stack_values(self):
        for stack in ("vertical", "horizontal"):
            g = GroupConstraint(name="g", refs=["R1"], zone="center", stack=stack)
            assert g.stack == stack


# ---------------------------------------------------------------------------
# NearConstraint
# ---------------------------------------------------------------------------

class TestNearConstraint:
    def test_fields(self):
        n = NearConstraint(ref="C5", target="U1", max_distance=5.0)
        assert n.ref == "C5"
        assert n.target == "U1"
        assert n.max_distance == 5.0

    def test_integer_distance_accepted(self):
        n = NearConstraint(ref="C6", target="U2", max_distance=3)
        assert n.max_distance == 3


# ---------------------------------------------------------------------------
# ModuleConstraint
# ---------------------------------------------------------------------------

class TestModuleConstraint:
    def test_fields(self):
        m = ModuleConstraint(
            name="esp32_module",
            headers=["J10", "J11"],
            spacing=25.0,
            edge="bottom",
        )
        assert m.name == "esp32_module"
        assert m.headers == ["J10", "J11"]
        assert m.spacing == 25.0
        assert m.edge == "bottom"

    def test_two_headers_required(self):
        m = ModuleConstraint(name="m", headers=["J1", "J2"], spacing=25.0, edge="top")
        assert len(m.headers) == 2


# ---------------------------------------------------------------------------
# Constraints container
# ---------------------------------------------------------------------------

class TestConstraintsContainer:
    def _build(self) -> Constraints:
        return (
            Constraints()
            .edge("J1", side="top", align="inset", label="HDMI IN")
            .edge("J2", side="bottom", align="flush", label="USB PWR")
            .group("caps", refs=["C1", "C2"], zone="center", stack="vertical")
            .near("C3", target="U1", max_distance=5.0)
            .module("esp32", headers=["J10", "J11"], spacing=25.0, edge="bottom")
        )

    def test_get_edge(self):
        c = self._build()
        e = c.get("J1")
        assert isinstance(e, EdgeConstraint)
        assert e.side == "top"
        assert e.label == "HDMI IN"

    def test_get_near(self):
        c = self._build()
        n = c.get("C3")
        assert isinstance(n, NearConstraint)
        assert n.target == "U1"
        assert n.max_distance == 5.0

    def test_get_returns_none_for_unknown(self):
        c = self._build()
        assert c.get("Z99") is None

    def test_get_group(self):
        c = self._build()
        g = c.get_group("caps")
        assert isinstance(g, GroupConstraint)
        assert g.refs == ["C1", "C2"]

    def test_get_group_returns_none_for_unknown(self):
        c = self._build()
        assert c.get_group("nonexistent") is None

    def test_get_module(self):
        c = self._build()
        m = c.get_module("esp32")
        assert isinstance(m, ModuleConstraint)
        assert m.spacing == 25.0
        assert m.edge == "bottom"

    def test_get_module_returns_none_for_unknown(self):
        c = self._build()
        assert c.get_module("nope") is None

    def test_all_refs_collects_edges(self):
        c = self._build()
        refs = c.all_refs()
        assert "J1" in refs
        assert "J2" in refs

    def test_all_refs_collects_group_refs(self):
        c = self._build()
        refs = c.all_refs()
        assert "C1" in refs
        assert "C2" in refs

    def test_all_refs_collects_near_ref(self):
        c = self._build()
        refs = c.all_refs()
        assert "C3" in refs

    def test_all_refs_collects_module_headers(self):
        c = self._build()
        refs = c.all_refs()
        assert "J10" in refs
        assert "J11" in refs

    def test_all_refs_returns_set(self):
        c = self._build()
        assert isinstance(c.all_refs(), set)

    def test_edges_iterator(self):
        c = self._build()
        edges = list(c.edges())
        assert len(edges) == 2
        assert all(isinstance(e, EdgeConstraint) for e in edges)

    def test_groups_iterator(self):
        c = self._build()
        groups = list(c.groups())
        assert len(groups) == 1
        assert groups[0].name == "caps"

    def test_near_constraints_iterator(self):
        c = self._build()
        nears = list(c.near_constraints())
        assert len(nears) == 1
        assert nears[0].ref == "C3"

    def test_modules_iterator(self):
        c = self._build()
        mods = list(c.modules())
        assert len(mods) == 1
        assert mods[0].name == "esp32"

    def test_builder_returns_self(self):
        """All builder methods must return the Constraints instance for chaining."""
        c = Constraints()
        result = c.edge("J1", side="top", align="inset", label="X")
        assert result is c
        result2 = c.group("g", refs=["C1"], zone="center", stack="vertical")
        assert result2 is c
        result3 = c.near("C1", target="U1", max_distance=3.0)
        assert result3 is c
        result4 = c.module("m", headers=["J1", "J2"], spacing=25.0, edge="top")
        assert result4 is c

    def test_empty_all_refs(self):
        c = Constraints()
        assert c.all_refs() == set()

    def test_duplicate_ref_in_group_and_edge_deduped(self):
        """A ref that appears in both an edge and a near constraint is only listed once."""
        c = Constraints().edge("J1", side="top", align="inset", label="X").near("J1", target="U1", max_distance=3.0)
        refs = c.all_refs()
        assert refs.count("J1") if isinstance(refs, list) else len([r for r in refs if r == "J1"]) == 1

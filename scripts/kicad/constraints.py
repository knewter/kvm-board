"""Placement constraint data model for the declarative PCB pipeline.

Describes WHERE components go on a board (not what they are electrically).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterator


# ---------------------------------------------------------------------------
# Individual constraint types
# ---------------------------------------------------------------------------

@dataclass
class EdgeConstraint:
    """A connector that lives on a board edge.

    Parameters
    ----------
    ref:
        Component reference designator (e.g. "J1").
    side:
        Which board edge — "top", "bottom", "left", or "right".
    align:
        Positioning style:
        - "pcb_edge_marker": body overhangs the board edge
        - "flush": component body sits flush with the edge, fully on board
        - "inset": component is inset from the edge (default)
    label:
        USGC-style silkscreen label (e.g. "KV-01 HDMI IN").
    rotation:
        Optional rotation override in degrees.  None means auto-detect from
        the chosen side.
    """

    ref: str
    side: str
    align: str
    label: str
    position: float | None = None  # optional hint: mm along edge. None = auto-distribute
    rotation: float | None = None
    pcb_edge_offset: float | None = None  # Y offset from footprint origin to PCB Edge marker (mm)


@dataclass
class GroupConstraint:
    """A set of components that should be placed together in a named zone.

    Parameters
    ----------
    name:
        Logical group name (e.g. "decoupling_caps").
    refs:
        Component reference designators that belong to the group.
    zone:
        Named placement area, e.g. "under_module:ESP32", "center",
        "bottom_right_clear".
    stack:
        Arrangement direction — "vertical" or "horizontal".
    spacing:
        Centre-to-centre distance between consecutive components in mm.
    """

    name: str
    refs: list[str]
    zone: str
    stack: str
    spacing: float = 4.0
    orientation: str | None = None


@dataclass
class NearConstraint:
    """Keep *ref* within *max_distance* mm of *target*.

    Parameters
    ----------
    ref:
        Component that must stay close to *target*.
    target:
        Anchor reference designator.
    max_distance:
        Maximum allowed distance in mm between component centres.
    """

    ref: str
    target: str
    max_distance: float


@dataclass
class FixedConstraint:
    """Lock a component at an absolute board coordinate."""

    ref: str
    x: float
    y: float
    rotation: float | None = None


@dataclass
class ExclusionZone:
    """A rectangular area where no components may be placed.

    Parameters
    ----------
    name:
        Descriptive name (e.g. "cartouche", "mounting_hole_clearance").
    x1, y1, x2, y2:
        Rectangle bounds in mm relative to board origin.
        Can also use "right", "bottom" anchors via helper methods.
    """
    name: str
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass
class ManufacturingConstraint:
    """Fabrication design-rule limits.

    Parameters
    ----------
    min_component_clearance:
        Minimum clearance between component bodies in mm.
    min_edge_clearance:
        Minimum clearance from component to board edge in mm.
    min_via_to_edge:
        Minimum via-centre to board-edge distance in mm.
    min_trace_width:
        Minimum copper trace width in mm.
    min_trace_clearance:
        Minimum copper-to-copper clearance in mm.
    min_via_diameter:
        Minimum via finished diameter in mm.
    min_via_drill:
        Minimum via drill diameter in mm.
    min_annular_ring:
        Minimum annular ring width in mm.
    fab:
        Optional fab identifier (e.g. "jlcpcb", "pcbway").
    """

    min_component_clearance: float = 0.5
    min_edge_clearance: float = 0.3
    min_via_to_edge: float = 0.5
    min_trace_width: float = 0.15
    min_trace_clearance: float = 0.15
    min_via_diameter: float = 0.45
    min_via_drill: float = 0.2
    min_annular_ring: float = 0.13
    fab: str | None = None


@dataclass
class AnchoredExclusion:
    """A no-placement region whose bounds are computed relative to a board
    feature at runtime (corner, edge strip, or component bounding box).

    Exactly one of *corner*, *edge*, or *around* must be set.

    Parameters
    ----------
    name:
        Descriptive identifier.
    corner:
        Board corner anchor — "top_left", "top_right", "bottom_left",
        or "bottom_right".
    edge:
        Board edge strip — "top", "bottom", "left", or "right".
    around:
        Reference designator whose bounding box is used as the anchor.
    width:
        Width of the exclusion rectangle in mm (required for corner/around).
    height:
        Height of the exclusion rectangle in mm (required for corner/around).
    depth:
        Depth of the exclusion strip in mm (used with *edge*).
    margin:
        Extra margin added around the anchor area in mm.
    """

    name: str
    corner: str | None = None
    edge: str | None = None
    around: str | None = None
    width: float | None = None
    height: float | None = None
    depth: float | None = None
    margin: float = 0.0


@dataclass
class ModuleConstraint:
    """A dual-header through-hole socket for a daughter module (e.g. ESP32-S3).

    Parameters
    ----------
    name:
        Logical module name.
    headers:
        Exactly two reference designators — the two parallel header rows.
    spacing:
        Distance between the two header centre-lines in mm (e.g. 25 mm for
        the standard ESP32 module width).
    edge:
        Board edge that the module is oriented toward.
    """

    name: str
    headers: list[str]
    spacing: float
    edge: str
    body_clearance: float = 3.0


# ---------------------------------------------------------------------------
# Container / builder
# ---------------------------------------------------------------------------

@dataclass
class Constraints:
    """Container for all placement constraints, with a fluent builder API."""

    _edges: list[EdgeConstraint] = field(default_factory=list, repr=False)
    _groups: list[GroupConstraint] = field(default_factory=list, repr=False)
    _nears: list[NearConstraint] = field(default_factory=list, repr=False)
    _fixed: list[FixedConstraint] = field(default_factory=list, repr=False)
    _modules: list[ModuleConstraint] = field(default_factory=list, repr=False)
    _exclusions: list[ExclusionZone] = field(default_factory=list, repr=False)
    _anchored: list[AnchoredExclusion] = field(default_factory=list, repr=False)
    _manufacturing: ManufacturingConstraint | None = field(default=None, repr=False)

    # ------------------------------------------------------------------
    # Builder methods
    # ------------------------------------------------------------------

    def edge(
        self,
        ref: str,
        *,
        side: str,
        align: str,
        label: str,
        position: float | None = None,
        rotation: float | None = None,
        pcb_edge_offset: float | None = None,
    ) -> "Constraints":
        """Add an EdgeConstraint and return *self* for chaining."""
        self._edges.append(EdgeConstraint(ref=ref, side=side, align=align, label=label, position=position, rotation=rotation, pcb_edge_offset=pcb_edge_offset))
        return self

    def group(
        self,
        name: str,
        *,
        refs: list[str],
        zone: str,
        stack: str,
        spacing: float = 4.0,
        orientation: str | None = None,
    ) -> "Constraints":
        """Add a GroupConstraint and return *self* for chaining."""
        self._groups.append(GroupConstraint(name=name, refs=refs, zone=zone, stack=stack, spacing=spacing, orientation=orientation))
        return self

    def near(
        self,
        ref: str,
        *,
        target: str,
        max_distance: float,
    ) -> "Constraints":
        """Add a NearConstraint and return *self* for chaining."""
        self._nears.append(NearConstraint(ref=ref, target=target, max_distance=max_distance))
        return self

    def fixed(
        self,
        ref: str,
        *,
        x: float,
        y: float,
        rotation: float | None = None,
    ) -> "Constraints":
        """Add a FixedConstraint and return *self* for chaining."""
        self._fixed.append(FixedConstraint(ref=ref, x=x, y=y, rotation=rotation))
        return self

    def module(
        self,
        name: str,
        *,
        headers: list[str],
        spacing: float,
        edge: str,
        body_clearance: float = 3.0,
    ) -> "Constraints":
        """Add a ModuleConstraint and return *self* for chaining."""
        self._modules.append(ModuleConstraint(name=name, headers=headers, spacing=spacing, edge=edge, body_clearance=body_clearance))
        return self

    def exclude(
        self,
        name: str,
        *,
        x1: float | None = None,
        y1: float | None = None,
        x2: float | None = None,
        y2: float | None = None,
        corner: str | None = None,
        edge: str | None = None,
        around: str | None = None,
        width: float | None = None,
        height: float | None = None,
        depth: float | None = None,
        margin: float = 0.0,
    ) -> "Constraints":
        """Add an exclusion zone — no components may be placed here.

        For absolute coordinates supply *x1*, *y1*, *x2*, *y2* (all four
        required).  For anchored zones supply exactly one of *corner*,
        *edge*, or *around* (absolute coords must be absent).
        """
        _abs = (x1, y1, x2, y2)
        _abs_set = [v is not None for v in _abs]
        _anchors = [corner, edge, around]
        _anchor_set = any(a is not None for a in _anchors)

        if _anchor_set:
            # Anchored path — reject any absolute coords
            if any(_abs_set):
                raise ValueError(
                    f"exclude({name!r}): cannot combine absolute coords (x1/y1/x2/y2) "
                    "with anchored params (corner/edge/around)"
                )
            self._anchored.append(AnchoredExclusion(
                name=name,
                corner=corner,
                edge=edge,
                around=around,
                width=width,
                height=height,
                depth=depth,
                margin=margin,
            ))
        else:
            # Absolute path — all four coords required
            if not all(_abs_set):
                missing = [name_ for name_, v in zip(("x1", "y1", "x2", "y2"), _abs_set) if not v]
                raise ValueError(
                    f"exclude({name!r}): absolute exclusion zone requires x1, y1, x2, y2 — "
                    f"missing: {missing}"
                )
            self._exclusions.append(ExclusionZone(name=name, x1=x1, y1=y1, x2=x2, y2=y2))  # type: ignore[arg-type]
        return self

    def manufacturing(self, **kwargs) -> "Constraints":
        """Set manufacturing constraints and return *self* for chaining.

        Keyword arguments are forwarded to :class:`ManufacturingConstraint`.
        """
        self._manufacturing = ManufacturingConstraint(**kwargs)
        return self

    def mfg(self) -> ManufacturingConstraint:
        """Return the active :class:`ManufacturingConstraint`.

        Returns a default instance if :meth:`manufacturing` has not been
        called.
        """
        if self._manufacturing is None:
            return ManufacturingConstraint()
        return self._manufacturing

    # ------------------------------------------------------------------
    # Lookup methods
    # ------------------------------------------------------------------

    def get(self, ref: str) -> EdgeConstraint | NearConstraint | None:
        """Return the EdgeConstraint or NearConstraint for *ref*, or None."""
        for e in self._edges:
            if e.ref == ref:
                return e
        for n in self._nears:
            if n.ref == ref:
                return n
        return None

    def get_group(self, name: str) -> GroupConstraint | None:
        """Return the GroupConstraint named *name*, or None."""
        for g in self._groups:
            if g.name == name:
                return g
        return None

    def get_module(self, name: str) -> ModuleConstraint | None:
        """Return the ModuleConstraint named *name*, or None."""
        for m in self._modules:
            if m.name == name:
                return m
        return None

    def all_refs(self) -> set[str]:
        """Return the set of all component designators referenced by any constraint."""
        refs: set[str] = set()
        for e in self._edges:
            refs.add(e.ref)
        for g in self._groups:
            refs.update(g.refs)
        for n in self._nears:
            refs.add(n.ref)
        for f in self._fixed:
            refs.add(f.ref)
        for m in self._modules:
            refs.update(m.headers)
        return refs

    # ------------------------------------------------------------------
    # Iterators
    # ------------------------------------------------------------------

    def edges(self) -> Iterator[EdgeConstraint]:
        """Iterate over all EdgeConstraints."""
        return iter(self._edges)

    def groups(self) -> Iterator[GroupConstraint]:
        """Iterate over all GroupConstraints."""
        return iter(self._groups)

    def near_constraints(self) -> Iterator[NearConstraint]:
        """Iterate over all NearConstraints."""
        return iter(self._nears)

    def fixed_constraints(self) -> Iterator[FixedConstraint]:
        """Iterate over all FixedConstraints."""
        return iter(self._fixed)

    def modules(self) -> Iterator[ModuleConstraint]:
        """Iterate over all ModuleConstraints."""
        return iter(self._modules)

    def exclusions(self) -> Iterator[ExclusionZone]:
        """Iterate over all ExclusionZones."""
        return iter(self._exclusions)

    def anchored_exclusions(self) -> Iterator[AnchoredExclusion]:
        """Iterate over all AnchoredExclusions."""
        return iter(self._anchored)

    @classmethod
    def from_toml(cls, path: str) -> "Constraints":
        """Load constraints from a TOML file."""
        import tomllib
        with open(path, "rb") as f:
            data = tomllib.load(f)

        c = cls()
        for m in data.get("modules", []):
            c.module(m["name"], headers=m["headers"], spacing=m["spacing"], edge=m["edge"],
                     body_clearance=m.get("body_clearance", 5.0))
        for e in data.get("edges", []):
            c.edge(e["ref"], side=e["side"], align=e["align"], label=e.get("label", ""),
                   position=e.get("position"), rotation=e.get("rotation"),
                   pcb_edge_offset=e.get("pcb_edge_offset"))
        for g in data.get("groups", []):
            c.group(g["name"], refs=g["refs"], zone=g.get("zone", "center"),
                    stack=g.get("stack", "horizontal"), spacing=g.get("spacing", 2))
        for n in data.get("near", []):
            c.near(n["ref"], target=n["target"], max_distance=n["max_distance"])
        for f in data.get("fixed", []):
            c.fixed(f["ref"], x=f["x"], y=f["y"], rotation=f.get("rotation"))
        for ex in data.get("exclusions", []):
            c.exclude(ex["name"], corner=ex["corner"], width=ex["width"],
                      height=ex["height"], margin=ex.get("margin", 1.0))
        return c

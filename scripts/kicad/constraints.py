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


# ---------------------------------------------------------------------------
# Container / builder
# ---------------------------------------------------------------------------

@dataclass
class Constraints:
    """Container for all placement constraints, with a fluent builder API."""

    _edges: list[EdgeConstraint] = field(default_factory=list, repr=False)
    _groups: list[GroupConstraint] = field(default_factory=list, repr=False)
    _nears: list[NearConstraint] = field(default_factory=list, repr=False)
    _modules: list[ModuleConstraint] = field(default_factory=list, repr=False)
    _exclusions: list[ExclusionZone] = field(default_factory=list, repr=False)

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
    ) -> "Constraints":
        """Add an EdgeConstraint and return *self* for chaining."""
        self._edges.append(EdgeConstraint(ref=ref, side=side, align=align, label=label, position=position, rotation=rotation))
        return self

    def group(
        self,
        name: str,
        *,
        refs: list[str],
        zone: str,
        stack: str,
        spacing: float = 4.0,
    ) -> "Constraints":
        """Add a GroupConstraint and return *self* for chaining."""
        self._groups.append(GroupConstraint(name=name, refs=refs, zone=zone, stack=stack, spacing=spacing))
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

    def module(
        self,
        name: str,
        *,
        headers: list[str],
        spacing: float,
        edge: str,
    ) -> "Constraints":
        """Add a ModuleConstraint and return *self* for chaining."""
        self._modules.append(ModuleConstraint(name=name, headers=headers, spacing=spacing, edge=edge))
        return self

    def exclude(
        self,
        name: str,
        *,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
    ) -> "Constraints":
        """Add an ExclusionZone — no components may be placed here."""
        self._exclusions.append(ExclusionZone(name=name, x1=x1, y1=y1, x2=x2, y2=y2))
        return self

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

    def modules(self) -> Iterator[ModuleConstraint]:
        """Iterate over all ModuleConstraints."""
        return iter(self._modules)

    def exclusions(self) -> Iterator[ExclusionZone]:
        """Iterate over all ExclusionZones."""
        return iter(self._exclusions)

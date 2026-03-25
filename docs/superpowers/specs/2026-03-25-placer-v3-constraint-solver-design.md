# Placer V3: Constraint-Solving Placement Algorithm

**Date:** 2026-03-25
**Status:** Design
**Replaces:** Placer V2 (greedy bin-packing with `find_free_rect`)

## Problem

The V2 placer uses greedy sequential placement — each group grabs the largest available rectangle, marking it occupied before the next group runs. This causes:

1. **Crowding:** Everything piles into one region because the "largest area" heuristic picks the same corner repeatedly.
2. **Order dependence:** Placement quality depends on group declaration order, which is fragile and non-obvious.
3. **Silent overlaps:** Labels and component bodies can overlap because labels are placed as an afterthought, not tracked in the collision system from the start.
4. **Hardcoded values:** Magic numbers scattered across `regions.py`, `layout_board.py`, and `occupied.py` that should be in config/constraints.

## Design Goals

- **Zero overlaps guaranteed.** The algorithm must not produce overlapping components, labels, or footprints. If placement is impossible, it fails with a diagnostic — never silently overlaps.
- **Space-filling.** Components spread across available board area rather than packing into one region.
- **No hardcoded coordinates.** Every position, margin, clearance, and dimension comes from `BoardConfig`, `Constraints`, or `ManufacturingConstraint`.
- **Flexible constraint model.** Easy to add new constraint types, change hard/soft classification, or tune weights without rewriting the algorithm.
- **Debuggable.** Each phase's output is inspectable. When a component lands somewhere unexpected, you can trace exactly why.

## Architecture: Three-Phase Pipeline

```
Phase 1: Anchor Placement (deterministic)
  Modules → Edge connectors → Near-constrained components
  Strong positional constraints → compute directly from geometry.

Phase 2: Free Placement (density-weighted constraint solving)
  Remaining groups/components → feasible region → density-weighted centroid.
  Spreads components across the board.

Phase 3: Legalization (iterative overlap resolver)
  ALL components → detect overlaps → minimum displacement push-apart → repeat
  until zero violations. Hard guarantee: no overlaps in output.
```

### Phase 1: Anchor Placement

Components with strong positional constraints. Placed first because they have the fewest degrees of freedom.

**Step 1a — Modules:**
Module headers pinned to edges based on `ModuleConstraint.edge` and `ModuleConstraint.spacing`. Vertical centering computed from actual pad extent (read from footprint geometry via kipy). No change from V2 logic, but all constants (`edge_inset`, `body_clearance`) come from the constraint object.

**Step 1b — Edge connectors:**
Distributed along their declared edge, avoiding ranges blocked by module headers. Connector depth and edge margin derived from `ManufacturingConstraint.min_edge_clearance` and actual footprint bounding box depth — not hardcoded.

PCB Edge marker offsets extracted from footprint geometry (grep for "PCB Edge" text in footprint, compute offset from center). The current `pcb_edge_y = 3.5 if ref == "J6" else None` hack is removed.

**Step 1c — Near-constrained components:**
Components with `NearConstraint` placed relative to their target. A dependency graph is built from near-constraints and topologically sorted. If target A has a near-constraint to target B, B is placed first. The expanding-ring search from V2 `near.py` is reused for finding the actual position.

**Registration:** All anchored components are registered in `PlacementState` with both body rect AND label rect as occupied space. Labels are first-class collision objects from phase 1 onward.

### Phase 2: Free Placement

Components not covered by any phase 1 constraint. This replaces the `find_free_rect` + "largest area wins" approach entirely.

**Algorithm: Feasible Region Centroid with Density Weighting**

For each unplaced component or group (ordered largest bounding box first):

1. **Compute feasible region.** Start with full board rect, subtract:
   - All occupied rects (bodies + labels) inflated by `ManufacturingConstraint.min_component_clearance`
   - All exclusion zones
   - Board edge clearance strip (`ManufacturingConstraint.min_edge_clearance`)
   - If the group has a zone hint and intersecting with that zone produces a non-empty feasible region, use the intersection. Otherwise fall back to full board.

2. **Compute density-weighted centroid.** Divide the board into a coarse grid (cell size configurable, default 5mm). Each cell gets a density score = ratio of occupied area within it. The centroid of the feasible region is computed with each point weighted by `1 / (1 + local_density)`. This pulls placement toward empty areas.

3. **Place at centroid.** Position the component/group centered on the weighted centroid. Register body + label in `PlacementState`.

**Group stacking:** Groups are stacked (vertical/horizontal per `GroupConstraint.stack`) as a unit, then the unit's bounding box is placed via the centroid algorithm. Internal group layout uses the existing `_stack_in_rect` logic from V2.

**Ordering heuristic:** Largest bounding box first. This is a heuristic for phase 2 quality, not a correctness requirement — phase 3 fixes any problems.

### Phase 3: Legalization

The hard guarantee. Takes the output of phases 1+2 and produces an overlap-free layout.

**Algorithm: Iterative Minimum Displacement**

```python
for iteration in range(max_iterations):  # default 200
    violations = find_all_overlaps(all_bodies + all_labels)
    if not violations:
        break
    for (rect_a, rect_b, overlap) in violations:
        dx = overlap width
        dy = overlap height
        # Push along shorter axis (less disruption)
        if dx < dy:
            shift rect_a left by dx/2, rect_b right by dx/2
        else:
            shift rect_a up by dy/2, rect_b down by dy/2
        # Clamp both to board bounds
        # If a label, move its parent component instead
    update all positions in PlacementState
else:
    # max_iterations reached with violations remaining
    raise PlacementError with diagnostic:
    # - which components overlap
    # - overlap geometry
    # - suggestion: "board may be too small" or "constraint conflict"
```

**Label handling:** Labels move with their parent component (fixed offset from component center). The offset is read from footprint geometry via kipy at the start of each legalization run and stored as `(parent_ref, dx, dy)` in `PlacementState.label_rects`. If a label-vs-body overlap is detected, the label's parent component is displaced — labels never float independently.

**Termination:** The algorithm is NOT guaranteed to converge monotonically — resolving overlap between A and B can create new overlaps with C and D, so total overlap area may increase on some iterations. The `max_iterations` cap (default 200) is the real safety net. To detect stalls, track total overlap area per iteration. If it has not decreased over the last 20 iterations, terminate early with a diagnostic.

If the iteration limit is reached with violations remaining, the placer fails with a hard error: which components still overlap, overlap geometry, and a suggestion ("board may be too small" or "constraint conflict"). This is a real design error to surface, not something to silently accept.

## What Gets Deleted

| Current Code | Disposition |
|---|---|
| `occupied.py: find_free_rect()` | Deleted. Replaced by feasible-region centroid in phase 2. |
| `occupied.py: _maximal_free_rects()` | Deleted. No longer needed — feasible regions computed differently. |
| `occupied.py: _HEIGHT_DEFAULTS` dict | Moved to `BoardConfig` or read from footprint library data. |
| `regions.py: _TOP_STRIP_HEIGHT = 20.0` | Deleted. Strip heights derived from board dimensions or constraints. |
| `regions.py: _BOTTOM_STRIP_HEIGHT = 20.0` | Deleted. Same. |
| `layout_board.py: pcb_edge_y = 3.5 if ref == "J6"` | Deleted. PCB Edge offset read from footprint geometry. |
| `layout_board.py: margin = 2.0` (edge connector) | Replaced by `ManufacturingConstraint.min_edge_clearance`. |
| `layout_board.py: connector_depth = max(widths) + 5` | Replaced by actual footprint depth + clearance margin. |

## What Gets Added

| New Code | Purpose |
|---|---|
| `placer/legalize.py` | Phase 3 overlap resolver. ~100 lines. |
| `placer/density.py` | Density grid computation for phase 2 centroid weighting. ~60 lines. |
| `placer/feasible.py` | Feasible region computation (subtract occupied + exclusions from board). ~80 lines. |
| `PlacementState.label_rects` | Label tracking alongside body rects. Modification to existing `occupied.py`. |

## What Gets Modified

| File | Change |
|---|---|
| `occupied.py` | Remove `find_free_rect`, `_maximal_free_rects`. Add label rect tracking. Keep `PlacementState.place()`, `is_free()`, `occupied` list. |
| `groups.py` | Remove free-rect search. Call feasible-region centroid instead. Keep `_stack_in_rect`, `_group_bbox`, `_rotated_sizes`. |
| `edge.py` | Remove reliance on hardcoded PCB Edge offsets from `layout_board.py`. Read PCB Edge marker offset from footprint geometry. Derive connector depth and edge margin from `ManufacturingConstraint`. |
| `near.py` | No algorithm changes. Orchestration change: called from Phase 1c after topological sort of near-constraint dependency graph (sort logic lives in `layout_board.py`). |
| `regions.py` | Remove hardcoded strip heights. Derive from board config. Keep `resolve_region`, `resolve_exclusions`. |
| `layout_board.py` | Restructure `main()` into three phases. Remove hardcoded geometry hacks (J6 PCB Edge hack, margin constants). Keep all kipy interaction helpers. |
| `board_config.py` | Add `density_grid_cell_size`, `max_legalization_iterations` fields with sensible defaults. |
| `constraints.py` | No structural changes. Possibly add `weight` field to constraints for future soft-constraint tuning. |

## Constraint Classification

All constraints start with a default hard/soft classification. The design supports reclassifying by adding a `soft=True` parameter to any constraint builder method in the future.

| Constraint | Default | Meaning |
|---|---|---|
| No body-body overlap | Hard | Phase 3 enforces. Failure = error. |
| No label-label overlap | Hard | Phase 3 enforces. |
| No body-label overlap | Hard | Phase 3 enforces. |
| All pads inside board | Hard | Phase 3 clamps + verifies. |
| Manufacturing clearances | Hard | Inflated rects in all phases. |
| Edge connector on declared side | Hard | Phase 1 pins to edge. |
| Near-constraint max_distance | Hard | Phase 1c ring search. Failure = error. |
| Module header edge + spacing | Hard | Phase 1a direct computation. |
| Exclusion zones | Hard | Subtracted from feasible regions. |
| Group zone preference | Soft | Phase 2 intersects with zone, falls back to full board. |
| Even density distribution | Soft | Phase 2 density weighting. |
| Largest-first ordering | Soft | Phase 2 heuristic, phase 3 corrects. |

## Configuration Surface

All tunable parameters and where they live:

| Parameter | Location | Default |
|---|---|---|
| Board dimensions | `BoardConfig.width`, `.height` | 110, 92 |
| Component clearance | `ManufacturingConstraint.min_component_clearance` | 0.5mm |
| Edge clearance | `ManufacturingConstraint.min_edge_clearance` | 0.3mm |
| Density grid cell size | `BoardConfig.density_grid_cell_size` | 5.0mm |
| Max legalization iterations | `BoardConfig.max_legalization_iterations` | 200 |
| Module edge inset | `ModuleConstraint.body_clearance` | 3.0mm |
| Group spacing | `GroupConstraint.spacing` | 4.0mm |
| Near-constraint distance | `NearConstraint.max_distance` | (required, no default) |

## Prior Art

Informed by research into open-source PCB placers:

- **kicad-auto-designer** — shelf-pack + force-directed relaxation + overlap resolution. Same three-phase pattern we use, adapted to our constraint vocabulary.
- **SA-PCB (OpenROAD)** — simulated annealing with HPWL cost. Good for 78-component boards but non-deterministic and harder to debug. We may add SA as an optional phase 2 alternative later.
- **Cypress (NVIDIA/Cornell, ISPD 2025)** — analytical Nesterov gradient descent with density penalty. State of the art but GPU-required and overkill for our scale. The density-penalty concept inspired our density-weighted centroid.
- **FD-Autoplacer** — force-directed KiCad plugin. Spring-mass spreading is conceptually similar to our phase 3 displacement, but we use discrete minimum-displacement instead of continuous force simulation for determinism.

## Testing Strategy

1. **Unit tests for each phase** — test feasible region computation, density weighting, overlap detection, displacement convergence independently.
2. **Integration test** — run full pipeline on the KVM board constraints, assert zero overlaps in output, assert all pads inside board.
3. **Regression test** — snapshot current V2 placement quality metrics (total wirelength, density variance), ensure V3 is equal or better.
4. **Adversarial test** — deliberately overcrowded board config to verify phase 3 fails gracefully with diagnostic instead of silent overlap.

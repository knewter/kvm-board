"""Post-routing fixup: re-route segments that pass through own-pair PTH pads.

When the diff pair router creates P and N traces by offsetting from a centerline,
the N trace can pass directly through the P pad (and vice versa) if the target
pads are large PTH pads. This module detects and fixes those overlaps by
re-routing the conflicting segment around the pad.
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple


def _point_to_segment_dist(px, py, sx, sy, ex, ey):
    """Minimum distance from point to segment."""
    dx, dy = ex - sx, ey - sy
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-12:
        return math.sqrt((px - sx)**2 + (py - sy)**2)
    t = max(0.0, min(1.0, ((px - sx) * dx + (py - sy) * dy) / len_sq))
    proj_x = sx + t * dx
    proj_y = sy + t * dy
    return math.sqrt((px - proj_x)**2 + (py - proj_y)**2)


def _segment_intersects_circle(sx, sy, ex, ey, cx, cy, r):
    """Check if a line segment passes within radius r of point (cx, cy)."""
    return _point_to_segment_dist(cx, cy, sx, sy, ex, ey) < r


def fixup_pth_pad_overlaps(results, pcb_data, config):
    """Fix segments that pass through own-pair PTH pads.

    For each diff pair result, checks if N segments pass through P pads
    (and vice versa). Replaces conflicting segments with a detour around
    the pad.

    Modifies results in-place.
    """
    total_fixed = 0

    # Collect all PTH pads by net_id
    pth_pads = {}
    for net_id, pads in pcb_data.pads_by_net.items():
        for pad in pads:
            if pad.drill > 0:
                pth_pads.setdefault(net_id, []).append(pad)

    if not pth_pads:
        return

    # Collect ALL vias from all results for cross-pair conflict checking
    all_vias = []
    for r in results:
        all_vias.extend(r.get('new_vias', []))

    for result in results:
        segments = result.get('new_segments', [])
        if not segments:
            continue

        # Group segments by net_id
        p_net_id = result.get('p_net_id')
        n_net_id = result.get('n_net_id')
        if p_net_id is None or n_net_id is None:
            continue

        new_segments = []
        for seg in segments:
            # Check if this segment conflicts with ANY PTH pad on a different net
            conflicting_pad = None
            for pad_net_id, pads in pth_pads.items():
                if pad_net_id == seg.net_id:
                    continue  # Same net — no conflict
                for pad in pads:
                    pad_r = max(pad.size_x, pad.size_y) / 2 + config.clearance
                    if _segment_intersects_circle(
                        seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                        pad.global_x, pad.global_y, pad_r
                    ):
                        conflicting_pad = pad
                        break
                if conflicting_pad:
                    break

            if conflicting_pad is None:
                new_segments.append(seg)
                continue

            # Detour around the pad: go to the side that's further from the pad
            pad_r = max(conflicting_pad.size_x, conflicting_pad.size_y) / 2
            clearance = pad_r + config.clearance + config.track_width / 2
            cx, cy = conflicting_pad.global_x, conflicting_pad.global_y

            # Detour away from segment midpoint
            mid_y = (seg.start_y + seg.end_y) / 2
            if mid_y < cy:
                detour_y = cy - clearance
            else:
                detour_y = cy + clearance

            # Create detour: start → (detour_x1, detour_y) → (detour_x2, detour_y) → end
            detour_x1 = cx - clearance
            detour_x2 = cx + clearance

            # Clamp to segment x range
            min_x = min(seg.start_x, seg.end_x)
            max_x = max(seg.start_x, seg.end_x)
            detour_x1 = max(detour_x1, min_x)
            detour_x2 = min(detour_x2, max_x)

            # Clamp detour x-range to avoid cross-pair vias
            via_min_dist = config.via_size / 2 + config.track_width / 2 + config.clearance
            for v in all_vias:
                if v.net_id == seg.net_id:
                    continue
                if abs(detour_y - v.y) < via_min_dist:
                    # This via is at the same y as our detour — keep x away from it
                    if v.x > detour_x1 and v.x < detour_x2:
                        # Via is within our detour x-range — clamp to avoid it
                        if v.x - detour_x1 < detour_x2 - v.x:
                            detour_x2 = v.x - via_min_dist  # Clamp east end west of via
                        else:
                            detour_x1 = v.x + via_min_dist  # Clamp west end east of via

            # Create replacement segments (same type as original)
            from kicad_parser import Segment
            segs_to_add = [
                Segment(seg.start_x, seg.start_y, detour_x1, detour_y,
                        seg.width, seg.layer, seg.net_id),
                Segment(detour_x1, detour_y, detour_x2, detour_y,
                        seg.width, seg.layer, seg.net_id),
                Segment(detour_x2, detour_y, seg.end_x, seg.end_y,
                        seg.width, seg.layer, seg.net_id),
            ]
            new_segments.extend(segs_to_add)
            total_fixed += 1

        result['new_segments'] = new_segments

    if total_fixed:
        print(f"  PTH pad fixup: rerouted {total_fixed} segments around pads")

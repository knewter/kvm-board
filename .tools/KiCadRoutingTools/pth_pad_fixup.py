"""Post-routing fixup: re-route segments that pass through PTH pads.

When the diff pair router creates P and N traces by offsetting from a centerline,
traces can pass through PTH pads on other nets. This module detects conflicts
and re-routes with detours, using a feedback loop to verify each detour is clean.
"""
from __future__ import annotations

import math
from typing import List, Tuple

from kicad_parser import Segment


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


def _segment_conflicts(seg, obstacles, min_dist):
    """Check if a segment conflicts with any obstacle (pad or via)."""
    for ox, oy, o_r in obstacles:
        dist = _point_to_segment_dist(ox, oy, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
        if dist < o_r + min_dist:
            return True
    return False


def _make_detour(seg, cx, cy, clearance, detour_y, all_obstacles, config):
    """Create a 3-segment detour around a pad at (cx, cy).

    Returns (segments, has_conflict) — the detour segments and whether
    they conflict with any obstacle.
    """
    detour_x1 = cx - clearance
    detour_x2 = cx + clearance

    # Clamp to segment x range
    min_x = min(seg.start_x, seg.end_x)
    max_x = max(seg.start_x, seg.end_x)
    detour_x1 = max(detour_x1, min_x)
    detour_x2 = min(detour_x2, max_x)

    # Clamp x-range to avoid obstacles at the detour y-level
    via_min_dist = config.via_size / 2 + config.track_width / 2 + config.clearance
    for ox, oy, o_r in all_obstacles:
        if abs(detour_y - oy) < via_min_dist + o_r:
            if detour_x1 < ox < detour_x2:
                # Obstacle within x-range — clamp to avoid
                if ox - detour_x1 < detour_x2 - ox:
                    detour_x2 = min(detour_x2, ox - via_min_dist - o_r)
                else:
                    detour_x1 = max(detour_x1, ox + via_min_dist + o_r)

    segs = [
        Segment(seg.start_x, seg.start_y, detour_x1, detour_y,
                seg.width, seg.layer, seg.net_id),
        Segment(detour_x1, detour_y, detour_x2, detour_y,
                seg.width, seg.layer, seg.net_id),
        Segment(detour_x2, detour_y, seg.end_x, seg.end_y,
                seg.width, seg.layer, seg.net_id),
    ]

    # Check if any detour segment conflicts with any obstacle
    min_clearance = config.track_width / 2 + config.clearance
    has_conflict = any(_segment_conflicts(s, all_obstacles, min_clearance) for s in segs)
    return segs, has_conflict


def fixup_pth_pad_overlaps(results, pcb_data, config, max_passes=3):
    """Fix segments that pass through PTH pads on different nets.

    Uses a feedback loop: try detour direction A, check for conflicts,
    try direction B if A conflicts, increase clearance if both conflict.
    Runs multiple passes since detours from one segment can create new
    conflicts with other pads.
    """
    # Collect all PTH pads by net_id
    pth_pads = {}
    for net_id, pads in pcb_data.pads_by_net.items():
        for pad in pads:
            if pad.drill > 0:
                pth_pads.setdefault(net_id, []).append(pad)

    if not pth_pads:
        return

    # Build obstacle list: all PTH pads + all vias, tagged with net_id
    # Format: (x, y, radius, net_id)
    all_obstacles_tagged = []
    for net_id, pads in pth_pads.items():
        for pad in pads:
            all_obstacles_tagged.append((pad.global_x, pad.global_y,
                                         max(pad.size_x, pad.size_y) / 2, net_id))
    for r in results:
        for v in r.get('new_vias', []):
            all_obstacles_tagged.append((v.x, v.y, v.size / 2, v.net_id))

    grand_total_fixed = 0

    for pass_num in range(max_passes):
        total_fixed = 0

        for result in results:
        segments = result.get('new_segments', [])
        if not segments:
            continue

        new_segments = []
        for seg in segments:
            # Find conflicting PTH pad on a different net
            conflicting_pad = None
            for pad_net_id, pads in pth_pads.items():
                if pad_net_id == seg.net_id:
                    continue
                for pad in pads:
                    pad_r = max(pad.size_x, pad.size_y) / 2 + config.clearance + config.track_width / 2
                    if _point_to_segment_dist(
                        pad.global_x, pad.global_y,
                        seg.start_x, seg.start_y, seg.end_x, seg.end_y
                    ) < pad_r:
                        conflicting_pad = pad
                        break
                if conflicting_pad:
                    break

            if conflicting_pad is None:
                new_segments.append(seg)
                continue

            # Build obstacle list excluding same-net obstacles
            obstacles_for_check = [(ox, oy, r) for ox, oy, r, nid in all_obstacles_tagged
                                   if nid != seg.net_id]

            pad_r = max(conflicting_pad.size_x, conflicting_pad.size_y) / 2
            cx, cy = conflicting_pad.global_x, conflicting_pad.global_y
            base_clearance = pad_r + config.clearance + config.track_width / 2

            # Try multiple detour strategies with feedback
            best_detour = None
            best_conflicts = True
            if config.verbose:
                print(f"    Fixing seg net={seg.net_id} ({seg.start_x:.1f},{seg.start_y:.1f})->({seg.end_x:.1f},{seg.end_y:.1f}) "
                      f"pad ({cx:.1f},{cy:.1f}) r={pad_r:.2f} obstacles={len(obstacles_for_check)}")

            for extra in [0.0, 0.1, 0.2, 0.5, 1.0]:
                clearance = base_clearance + extra
                # Try both directions
                for direction in [-1, 1]:
                    detour_y = cy + direction * clearance
                    segs, has_conflict = _make_detour(
                        seg, cx, cy, clearance, detour_y,
                        obstacles_for_check, config
                    )
                    if config.verbose:
                        print(f"      dir={direction} extra={extra} detour_y={detour_y:.2f} conflict={has_conflict}")
                    if not has_conflict:
                        best_detour = segs
                        best_conflicts = False
                        break
                if not best_conflicts:
                    break

            if best_detour and not best_conflicts:
                new_segments.extend(best_detour)
            elif best_detour:
                print(f"    WARNING: all detours conflict for net {seg.net_id} "
                      f"seg ({seg.start_x:.1f},{seg.start_y:.1f})->({seg.end_x:.1f},{seg.end_y:.1f}) "
                      f"around pad ({cx:.1f},{cy:.1f}), {len(obstacles_for_check)} obstacles")
                # All attempts conflicted — use the last one (best effort)
                new_segments.extend(best_detour)
            else:
                new_segments.append(seg)  # Keep original

            total_fixed += 1

        result['new_segments'] = new_segments

        grand_total_fixed += total_fixed
        if total_fixed == 0:
            break  # No more conflicts found

    if grand_total_fixed:
        print(f"  PTH pad fixup: rerouted {grand_total_fixed} segments around pads ({pass_num + 1} passes)")

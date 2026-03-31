"""Post-routing fixup: re-route segments that pass through PTH pads.

Detours traces perpendicular to their direction to avoid PTH pads,
with feedback loop that tries multiple offsets and directions.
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
    """Check if a segment conflicts with any obstacle."""
    for ox, oy, o_r in obstacles:
        dist = _point_to_segment_dist(ox, oy, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
        if dist < o_r + min_dist:
            return True
    return False


def _make_detour(seg, cx, cy, pad_clearance, offset_dist, direction, all_obstacles, config):
    """Create a 3-segment detour around a pad, perpendicular to the segment.

    The detour goes: start → waypoint1 → waypoint2 → end
    where waypoints are offset perpendicular to the segment direction.

    Args:
        seg: Original segment
        cx, cy: Pad center
        pad_clearance: Required clearance from pad center
        offset_dist: How far to offset perpendicular to segment
        direction: +1 or -1 (which side of the segment to detour)
        all_obstacles: List of (x, y, radius) obstacles
        config: Routing config
    """
    # Segment direction vector
    seg_dx = seg.end_x - seg.start_x
    seg_dy = seg.end_y - seg.start_y
    seg_len = math.sqrt(seg_dx**2 + seg_dy**2)
    if seg_len < 0.01:
        return [seg], True  # Degenerate segment

    # Normalized direction and perpendicular
    ux, uy = seg_dx / seg_len, seg_dy / seg_len
    # Perpendicular: rotate 90°
    px, py = -uy * direction, ux * direction

    # Waypoints: project pad center onto segment, then offset perpendicular
    # t = how far along the segment the pad center projects
    t = ((cx - seg.start_x) * ux + (cy - seg.start_y) * uy)
    t = max(0, min(seg_len, t))

    # Entry and exit points along the segment (before and after the pad)
    margin = pad_clearance * 1.2
    t1 = max(0, t - margin)
    t2 = min(seg_len, t + margin)

    # The four waypoints of the detour
    entry_x = seg.start_x + ux * t1
    entry_y = seg.start_y + uy * t1
    wp1_x = entry_x + px * offset_dist
    wp1_y = entry_y + py * offset_dist
    exit_x = seg.start_x + ux * t2
    exit_y = seg.start_y + uy * t2
    wp2_x = exit_x + px * offset_dist
    wp2_y = exit_y + py * offset_dist

    segs = [
        Segment(seg.start_x, seg.start_y, wp1_x, wp1_y, seg.width, seg.layer, seg.net_id),
        Segment(wp1_x, wp1_y, wp2_x, wp2_y, seg.width, seg.layer, seg.net_id),
        Segment(wp2_x, wp2_y, seg.end_x, seg.end_y, seg.width, seg.layer, seg.net_id),
    ]

    min_clearance = config.track_width / 2 + config.clearance
    has_conflict = any(_segment_conflicts(s, all_obstacles, min_clearance) for s in segs)
    return segs, has_conflict


def fixup_pth_pad_overlaps(results, pcb_data, config, max_passes=3):
    """Fix segments that pass through PTH pads on different nets.

    Uses perpendicular detours with feedback: tries both sides at
    increasing offsets, re-scans after each pass.
    """
    pth_pads = {}
    for net_id, pads in pcb_data.pads_by_net.items():
        for pad in pads:
            if pad.drill > 0:
                pth_pads.setdefault(net_id, []).append(pad)

    if not pth_pads:
        return

    all_obstacles_tagged = []
    for net_id, pads in pth_pads.items():
        for pad in pads:
            all_obstacles_tagged.append((pad.global_x, pad.global_y,
                                         max(pad.size_x, pad.size_y) / 2, net_id))
    for r in results:
        for v in r.get('new_vias', []):
            all_obstacles_tagged.append((v.x, v.y, v.size / 2, v.net_id))

    grand_total = 0

    for pass_num in range(max_passes):
        total_fixed = 0

        for result in results:
            segments = result.get('new_segments', [])
            if not segments:
                continue

            p_net_id = result.get('p_net_id')
            n_net_id = result.get('n_net_id')
            if p_net_id is None or n_net_id is None:
                continue

            new_segments = []
            for seg in segments:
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

                obstacles_for_check = [(ox, oy, r) for ox, oy, r, nid in all_obstacles_tagged
                                       if nid != seg.net_id]

                pad_r = max(conflicting_pad.size_x, conflicting_pad.size_y) / 2
                cx, cy = conflicting_pad.global_x, conflicting_pad.global_y
                base_clearance = pad_r + config.clearance + config.track_width / 2

                best_detour = None
                best_conflicts = True

                for extra in [0.0, 0.1, 0.2, 0.5, 1.0]:
                    offset = base_clearance + extra
                    for direction in [-1, 1]:
                        segs, has_conflict = _make_detour(
                            seg, cx, cy, base_clearance, offset, direction,
                            obstacles_for_check, config
                        )
                        if not has_conflict:
                            best_detour = segs
                            best_conflicts = False
                            break
                    if not best_conflicts:
                        break

                if best_detour and not best_conflicts:
                    new_segments.extend(best_detour)
                elif best_detour:
                    new_segments.extend(best_detour)
                else:
                    new_segments.append(seg)

                total_fixed += 1

            result['new_segments'] = new_segments

        grand_total += total_fixed
        if total_fixed == 0:
            break

    if grand_total:
        print(f"  PTH pad fixup: rerouted {grand_total} segments around pads ({pass_num + 1} passes)")

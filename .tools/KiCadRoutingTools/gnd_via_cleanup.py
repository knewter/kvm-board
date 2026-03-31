"""Post-routing cleanup — GND via removal and zone fill keepout generation.

Called after routing completes:
- Removes GND stitching vias that conflict with signal traces/vias.
- Generates keepout zones around signal via clusters to prevent zone fill shorts.
"""
from __future__ import annotations

import math
import uuid
from typing import Dict, List, Optional, Set, Tuple


def _point_to_segment_dist(px, py, sx, sy, ex, ey):
    """Minimum distance from point (px,py) to segment (sx,sy)-(ex,ey)."""
    dx, dy = ex - sx, ey - sy
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-12:
        return math.sqrt((px - sx)**2 + (py - sy)**2)
    t = max(0.0, min(1.0, ((px - sx) * dx + (py - sy) * dy) / len_sq))
    proj_x = sx + t * dx
    proj_y = sy + t * dy
    return math.sqrt((px - proj_x)**2 + (py - proj_y)**2)


def cleanup_gnd_vias(results, pcb_data, config, gnd_net_id):
    """Remove GND stitching vias that conflict with signal traces.

    Checks every GND via in results against every trace segment (from results
    AND pcb_data) on a different net. Removes conflicting vias in-place.
    """
    # Collect all segments: existing in PCB + newly routed
    all_segments = list(pcb_data.segments)
    for r in results:
        all_segments.extend(r.get('new_segments', []))

    total_gnd = sum(1 for r in results for v in r.get('new_vias', []) if v.net_id == gnd_net_id)
    if total_gnd == 0:
        return

    # Also collect all non-GND vias from results for via-to-via checking
    all_signal_vias = []
    for r in results:
        for v in r.get('new_vias', []):
            if v.net_id != gnd_net_id:
                all_signal_vias.append(v)

    print(f"  GND via cleanup: checking {total_gnd} GND vias against {len(all_segments)} segments, {len(all_signal_vias)} signal vias")

    total_removed = 0
    for r in results:
        vias = r.get('new_vias', [])
        if not vias:
            continue
        keep = []
        for via in vias:
            if via.net_id != gnd_net_id:
                keep.append(via)
                continue
            via_r = via.size / 2
            conflict = False
            for seg in all_segments:
                if seg.net_id == gnd_net_id:
                    continue
                dist = _point_to_segment_dist(
                    via.x, via.y,
                    seg.start_x, seg.start_y,
                    seg.end_x, seg.end_y
                )
                min_dist = via_r + seg.width / 2 + config.clearance
                if dist < min_dist:
                    conflict = True
                    break
            # Also check against vias on different nets (existing + newly routed)
            # Use 2x clearance to account for zone fill copper extending from GND via
            if not conflict:
                check_vias = list(pcb_data.vias) + all_signal_vias
                for other_via in check_vias:
                    if other_via.net_id == gnd_net_id:
                        continue
                    dist = math.sqrt((via.x - other_via.x)**2 + (via.y - other_via.y)**2)
                    min_dist = via_r + other_via.size / 2 + config.clearance * 2
                    if dist < min_dist:
                        conflict = True
                        break
            if conflict:
                total_removed += 1
            else:
                keep.append(via)
        r['new_vias'] = keep

    if total_removed:
        print(f"  GND via cleanup: removed {total_removed} conflicting vias")


def generate_via_cluster_keepouts(results, config, gnd_net_id):
    """Generate keepout zones around signal via clusters to prevent zone fill shorts.

    Finds clusters of signal vias from the routing results, computes a bounding
    box with margin, and returns KiCad rule_area S-expressions that prevent
    copper pour on F.Cu and B.Cu in those regions.

    Returns list of S-expression strings to insert into the PCB file.
    """
    # Collect all signal vias (non-GND) from results
    signal_vias = []
    for r in results:
        for v in r.get('new_vias', []):
            if v.net_id != gnd_net_id:
                signal_vias.append(v)

    if not signal_vias:
        return []

    # Find clusters: group vias within 5mm of each other
    clusters = []
    assigned = set()
    for i, v in enumerate(signal_vias):
        if i in assigned:
            continue
        cluster = [v]
        assigned.add(i)
        for j, v2 in enumerate(signal_vias):
            if j in assigned:
                continue
            if any(math.sqrt((v2.x - c.x)**2 + (v2.y - c.y)**2) < 5.0 for c in cluster):
                cluster.append(v2)
                assigned.add(j)
        if len(cluster) >= 2:
            clusters.append(cluster)

    if not clusters:
        return []

    # Extend keepout to cover the corridor between vias and any no-via zones
    # (ETH traces run from the via cluster through the no-via zone to J2)
    extra_x_max = 0.0
    if hasattr(config, 'no_via_zones') and config.no_via_zones:
        for zx1, zy1, zx2, zy2 in config.no_via_zones:
            extra_x_max = max(extra_x_max, max(zx1, zx2))

    # Generate keepout for each cluster
    margin = config.via_size / 2 + config.clearance + 0.1
    keepouts = []
    for cluster in clusters:
        xs = [v.x for v in cluster]
        ys = [v.y for v in cluster]
        x1 = min(xs) - margin - 2.0  # Extra 2mm west for trace exits
        y1 = min(ys) - margin - 1.0  # Extra 1mm vertical margin
        x2 = max(xs) + margin
        y2 = max(ys) + margin + 1.0
        # Extend to cover routing corridor to no-via zone
        if extra_x_max > x2:
            x2 = extra_x_max + margin

        for layer in ['F.Cu', 'B.Cu']:
            uid = str(uuid.uuid4())
            keepout = f'''\t(zone
\t\t(net "")
\t\t(layer "{layer}")
\t\t(uuid "{uid}")
\t\t(name "via_cluster_keepout")
\t\t(hatch edge 0.5)
\t\t(connect_pads
\t\t\t(clearance 0)
\t\t)
\t\t(min_thickness 0.25)
\t\t(keepout
\t\t\t(tracks allowed)
\t\t\t(vias allowed)
\t\t\t(pads allowed)
\t\t\t(copperpour not_allowed)
\t\t\t(footprints allowed)
\t\t)
\t\t(fill yes
\t\t\t(thermal_gap 0.5)
\t\t\t(thermal_bridge_width 0.5)
\t\t)
\t\t(polygon
\t\t\t(pts
\t\t\t\t(xy {x1:.6f} {y1:.6f}) (xy {x2:.6f} {y1:.6f}) (xy {x2:.6f} {y2:.6f}) (xy {x1:.6f} {y2:.6f})
\t\t\t)
\t\t)
\t)'''
            keepouts.append(keepout)

        net_names = set()
        for v in cluster:
            net_names.add(str(v.net_id))
        print(f"  Keepout zone: ({x1:.1f},{y1:.1f})-({x2:.1f},{y2:.1f}) on F.Cu+B.Cu "
              f"covering {len(cluster)} signal vias"
              f"{f' (margin {margin:.2f}mm)' if len(clusters) == 1 else ''}")

    return keepouts

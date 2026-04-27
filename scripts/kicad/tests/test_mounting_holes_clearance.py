import math
import re
from pathlib import Path


SLUGS = ["door-sec", "greenhouse-ctl", "pd-trigger", "relay4", "robocar"]
CLEARANCE_MM = 0.5


def blocks(text: str, opener: str):
    i = 0
    while True:
        start = text.find(opener, i)
        if start < 0:
            return
        depth = 0
        j = start
        while j < len(text):
            if text[j] == "(":
                depth += 1
            elif text[j] == ")":
                depth -= 1
                if depth == 0:
                    j += 1
                    break
            j += 1
        yield text[start:j]
        i = j


def fallback_size(footprint: str) -> tuple[float, float]:
    fp = footprint.upper()
    if "MOUNTINGHOLE_2.2" in fp:
        return 4.9, 4.9
    if "MOUNTINGHOLE" in fp:
        return 6.9, 6.9
    if "SONGLE" in fp:
        return 20.5, 16.0
    if "PINHEADER" in fp:
        match = re.search(r"_(\d+)X(\d+)_P([\d.]+)MM", fp)
        if match:
            rows = int(match.group(1))
            cols = int(match.group(2))
            pitch = float(match.group(3))
            return (rows - 1) * pitch + 3.54, (cols - 1) * pitch + 3.54
    return 3.0, 3.0


def footprint_box(block: str) -> dict[str, float | str]:
    footprint = re.match(r'\(footprint\s+"([^"]+)"', block).group(1)
    at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?", block[:1500])
    x = float(at.group(1))
    y = float(at.group(2))
    rot = float(at.group(3) or 0)

    xs: list[float] = []
    ys: list[float] = []
    for pad in re.finditer(r'\(pad\s+(?:"[^"]*"|[^\s()]+)\s+\S+\s+\S+', block):
        after = block[pad.start() : pad.start() + 700]
        pad_at = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)", after)
        size = re.search(r"\(size\s+([-\d.]+)\s+([-\d.]+)", after)
        if pad_at and size:
            px = float(pad_at.group(1))
            py = float(pad_at.group(2))
            pw = float(size.group(1))
            ph = float(size.group(2))
            xs.extend([px - pw / 2, px + pw / 2])
            ys.extend([py - ph / 2, py + ph / 2])

    for opener in ("(fp_line", "(fp_arc", "(fp_rect", "(fp_circle"):
        for item in blocks(block, opener):
            if "CrtYd" not in item:
                continue
            for pattern in (
                r"\(start\s+([-\d.]+)\s+([-\d.]+)\)",
                r"\(mid\s+([-\d.]+)\s+([-\d.]+)\)",
                r"\(end\s+([-\d.]+)\s+([-\d.]+)\)",
            ):
                for match in re.finditer(pattern, item):
                    xs.append(float(match.group(1)))
                    ys.append(float(match.group(2)))
            circle = re.search(
                r"\(center\s+([-\d.]+)\s+([-\d.]+)\).*?\(end\s+([-\d.]+)\s+([-\d.]+)\)",
                item,
                re.S,
            )
            if circle:
                cx, cy, ex, ey = map(float, circle.groups())
                radius = math.hypot(ex - cx, ey - cy)
                xs.extend([cx - radius, cx + radius])
                ys.extend([cy - radius, cy + radius])

    if xs and ys:
        min_x = min(xs)
        max_x = max(xs)
        min_y = min(ys)
        max_y = max(ys)
        width = max_x - min_x
        height = max_y - min_y
        local_cx = (min_x + max_x) / 2
        local_cy = (min_y + max_y) / 2
    else:
        width, height = fallback_size(footprint)
        local_cx = 0.0
        local_cy = 0.0

    angle = math.radians(rot)
    center_x = x + local_cx * math.cos(angle) - local_cy * math.sin(angle)
    center_y = y + local_cx * math.sin(angle) + local_cy * math.cos(angle)

    if abs((rot % 180) - 90) < 1:
        width, height = height, width

    return {"x": center_x, "y": center_y, "w": width, "h": height, "footprint": footprint}


def overlaps(a: dict, b: dict) -> bool:
    return (
        abs(a["x"] - b["x"]) < (a["w"] + b["w"]) / 2 + CLEARANCE_MM
        and abs(a["y"] - b["y"]) < (a["h"] + b["h"]) / 2 + CLEARANCE_MM
    )


def test_mounting_holes_clear_component_courtyards():
    repo = Path(__file__).resolve().parents[3]
    for slug in SLUGS:
        pcb = repo / "hardware" / "design" / slug / f"{slug}.kicad_pcb"
        text = pcb.read_text()
        components = []
        for block in blocks(text, "(footprint"):
            ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', block)
            if not ref:
                continue
            box = footprint_box(block)
            box["ref"] = ref.group(1)
            components.append(box)

        holes = [component for component in components if component["ref"].startswith("MH")]
        others = [component for component in components if not component["ref"].startswith("MH")]
        violations = [
            f"{hole['ref']} overlaps {other['ref']}"
            for hole in holes
            for other in others
            if overlaps(hole, other)
        ]
        assert not violations, f"{slug}: {', '.join(violations)}"

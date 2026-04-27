import tomllib
from pathlib import Path

MOUNTING_HOLE_VISUAL_RADIUS_MM = 5.0


def rect_hits_circle(box: dict[str, float], x: float, y: float, radius: float) -> bool:
    closest_x = max(box["x1"], min(x, box["x2"]))
    closest_y = max(box["y1"], min(y, box["y2"]))
    dx = x - closest_x
    dy = y - closest_y
    return (dx * dx + dy * dy) <= (radius * radius)


def default_bottom_right_cartouche_box(width: float, height: float) -> dict[str, float]:
    cart_w = width * 0.40
    cart_h = height * 0.20
    margin = 1.0
    inset = 0.5
    return {
        "x1": width - cart_w - margin + inset,
        "y1": height - cart_h - margin + inset,
        "x2": width - margin - inset,
        "y2": height - margin - inset,
    }


def test_fixed_mounting_holes_avoid_default_cartouche():
    repo = Path(__file__).resolve().parents[3]
    slugs = ["door-sec", "greenhouse-ctl", "pd-trigger", "relay4", "robocar"]

    for slug in slugs:
        design_dir = repo / "hardware" / "design" / slug
        with (design_dir / "main.toml").open("rb") as f:
            main = tomllib.load(f)
        with (design_dir / "constraints.toml").open("rb") as f:
            constraints = tomllib.load(f)

        width = main["board"]["width"]
        height = main["board"]["height"]
        cartouche = default_bottom_right_cartouche_box(width, height)

        for fixed in constraints.get("fixed", []):
            if not fixed["ref"].startswith("mech.MH"):
                continue
            # Use a visual footprint keepout, not only the drilled hole. The
            # M3 footprint has a 3.45mm courtyard radius before label/silk
            # readability margin, and the cartouche must not look crowded.
            assert not rect_hits_circle(
                cartouche,
                fixed["x"],
                fixed["y"],
                MOUNTING_HOLE_VISUAL_RADIUS_MM,
            ), (
                f"{slug} {fixed['ref']} at ({fixed['x']}, {fixed['y']}) "
                "overlaps the default bottom-right cartouche"
            )

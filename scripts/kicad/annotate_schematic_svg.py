#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Annotate kicad-cli schematic SVGs with `data-ref="REFDES"` click targets.

Two layers of hit targets are emitted:

  1. **Body-bbox rect** — when a sidecar `<sheet>.bboxes.json` is present
     (written by gen_kicad_schematic.py), each component gets a transparent
     `<rect data-ref="REF">` covering its full body bbox in mm. This makes
     clicks on the body interior register, not just the small refdes text.
  2. **Refdes-text rect** — for each `<text ...>REF</text>` matching the
     refdes pattern, a smaller hit rect + glyph tagging is added so hovers
     over the visible label still light up.

The site's WiringSection installs a click listener that maps `data-ref`
to a BOM row highlight + scroll. Idempotent — skips files already annotated.
"""
import json
import re
import sys
from pathlib import Path

REFDES = re.compile(r'^[A-Z]+\d+$')
TEXT_RE = re.compile(
    r'<text\s+x="([-\d.]+)"\s+y="([-\d.]+)"\s+'
    r'textLength="([-\d.]+)"\s+font-size="([-\d.]+)"[^>]*>([^<]+)</text>'
    r'\s*(<g\s+class="stroked-text">)'  # capture the immediately following stroked group too
)
ANNOTATED_MARK = "<!-- annotate_schematic_svg: refs -->"


def annotate(svg_text: str, force: bool = False, bboxes: dict[str, list[float]] | None = None) -> tuple[str, int]:
    if ANNOTATED_MARK in svg_text:
        if not force:
            return svg_text, 0
        # Strip prior annotation: <style> + marker, hit rects, body-bbox rects,
        # and any data-ref attributes on stroked-text groups (we'll re-add them).
        svg_text = re.sub(r'<style>[^<]*sch-ref-target[^<]*</style><!--[^>]*-->', '', svg_text)
        svg_text = re.sub(r'<rect class="sch-ref-target[^"]*"[^/]*/>', '', svg_text)
        svg_text = re.sub(
            r'<g class="stroked-text sch-ref-glyph" data-ref="[^"]*" style="[^"]*">',
            '<g class="stroked-text">',
            svg_text,
        )

    seen: set[tuple[str, str, str]] = set()  # (ref, x, y) dedupe
    # We do TWO inserts per match: a hit-rect BEFORE the invisible <text> (so
    # it sits beneath the visible glyph and catches hovers in the surrounding
    # padding) and a `data-ref` attribute injected into the immediately
    # following <g class="stroked-text"> (so hovers ON the visible glyph
    # bubble up to a tagged ancestor too).
    inserts: list[tuple[int, str]] = []
    g_replacements: list[tuple[int, int, str]] = []
    for m in TEXT_RE.finditer(svg_text):
        x, y, tlen, fsize, text, g_open = m.groups()
        text = text.strip()
        if not REFDES.match(text):
            continue
        key = (text, x, y)
        if key in seen:
            continue
        seen.add(key)
        pad_x = float(fsize) * 0.5
        pad_y = float(fsize) * 0.4
        cw = float(tlen) + 2 * pad_x
        ch = float(fsize) * 1.4 + 2 * pad_y
        cx = float(x)
        cy = float(y)
        rect = (
            f'<rect class="sch-ref-target" data-ref="{text}" '
            f'x="{cx - cw / 2:.4f}" y="{cy - ch / 2:.4f}" '
            f'width="{cw:.4f}" height="{ch:.4f}" '
            f'fill="transparent" stroke="none" '
            f'style="cursor:pointer;pointer-events:all;" />'
        )
        inserts.append((m.start(), rect))

        # Replace the captured `<g class="stroked-text">` opener with one
        # that also carries data-ref + cursor.
        g_open_start = m.start(6)
        g_open_end = m.end(6)
        new_g = (
            f'<g class="stroked-text sch-ref-glyph" data-ref="{text}" '
            f'style="cursor:pointer;">'
        )
        g_replacements.append((g_open_start, g_open_end, new_g))

    # Body-bbox hit rects: one per component from the sidecar JSON. Inserted
    # at the end of the SVG (just before </svg>) so they render on top in
    # z-order and catch clicks on the body interior. Transparent fill + a
    # bounding-box pointer-events mode so the entire bbox is clickable.
    body_rects: list[str] = []
    if bboxes:
        for ref, box in bboxes.items():
            if not REFDES.match(ref):
                continue
            x0, y0, x1, y1 = box
            body_rects.append(
                f'<rect class="sch-ref-target sch-ref-body" data-ref="{ref}" '
                f'x="{x0:.4f}" y="{y0:.4f}" '
                f'width="{x1 - x0:.4f}" height="{y1 - y0:.4f}" '
                f'fill="transparent" stroke="none" '
                f'style="cursor:pointer;pointer-events:bounding-box;" />'
            )

    if not inserts and not body_rects:
        return svg_text, 0

    # Apply both kinds of edits in a single linear pass. Replacements (g_open)
    # take priority at their position; rect inserts go before the text element.
    edits = []
    for pos, rect in inserts:
        edits.append((pos, pos, rect))            # insertion (start == end)
    for s, e, repl in g_replacements:
        edits.append((s, e, repl))
    edits.sort(key=lambda x: (x[0], x[1]))

    parts: list[str] = []
    cursor = 0
    for s, e, repl in edits:
        parts.append(svg_text[cursor:s])
        parts.append(repl)
        cursor = e
    parts.append(svg_text[cursor:])
    out = "".join(parts)

    # Highlight styles: hit rect (sch-ref-target) gets a yellow fill on hover;
    # the visible glyph group (sch-ref-glyph) gets coloured strokes so the
    # path itself recolours when a peer net match lights it up.
    style = (
        '<style>'
        '.sch-ref-target { transition: fill 0.12s, stroke 0.12s; }'
        '.sch-ref-target.sch-ref-self {'
        '  fill: #ffeb3b !important; fill-opacity: 0.32 !important;'
        '  stroke: #ffeb3b; stroke-opacity: 0.6; stroke-width: 0.5;'
        '}'
        '.sch-ref-target.sch-ref-peer {'
        '  fill: #6cf !important; fill-opacity: 0.22 !important;'
        '  stroke: #6cf; stroke-opacity: 0.5; stroke-width: 0.4;'
        '}'
        '.sch-ref-glyph.sch-ref-self path {'
        '  stroke: #c47a00 !important;'
        '}'
        '.sch-ref-glyph.sch-ref-peer path {'
        '  stroke: #2284c0 !important;'
        '}'
        '</style>'
    )
    # Inject after opening <svg ...> tag
    out = re.sub(r'(<svg[^>]*>)', r'\1' + style + ANNOTATED_MARK, out, count=1)

    # Inject body-bbox rects just before </svg>. Late-document order keeps
    # them on top so they catch clicks anywhere inside the component body.
    if body_rects:
        body_block = "".join(body_rects)
        out = re.sub(r'</svg>\s*\Z', body_block + '</svg>', out, count=1)
    return out, len(inserts) + len(body_rects)


def main():
    args = sys.argv[1:]
    force = False
    if "--force" in args:
        force = True
        args.remove("--force")
    if not args:
        print("usage: annotate_schematic_svg.py [--force] <svg_dir_or_file> [...]", file=sys.stderr)
        sys.exit(2)

    targets: list[Path] = []
    for arg in args:
        p = Path(arg)
        if p.is_dir():
            targets.extend(sorted(p.glob("*.svg")))
        elif p.is_file():
            targets.append(p)

    total_refs = 0
    total_files = 0
    for svg_path in targets:
        text = svg_path.read_text()
        # Look for sidecar bboxes JSON next to the SVG (preferred) or next to
        # the source .kicad_sch in hardware/design/<slug>/sch/.
        bboxes: dict[str, list[float]] | None = None
        candidates = [
            svg_path.with_suffix(".bboxes.json"),
        ]
        for c in candidates:
            if c.exists():
                try:
                    bboxes = json.loads(c.read_text())
                    break
                except json.JSONDecodeError:
                    pass
        new_text, n = annotate(text, force=force, bboxes=bboxes)
        if n > 0:
            svg_path.write_text(new_text)
            total_refs += n
            total_files += 1
            print(f"  annotated {svg_path.name}: {n} refs")
    print(f"annotate_schematic_svg: tagged {total_refs} refdes targets across {total_files}/{len(targets)} files")


if __name__ == "__main__":
    main()

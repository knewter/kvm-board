#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Annotate kicad-cli schematic SVGs with `data-ref="REFDES"` click targets.

`kicad-cli sch export svg` draws labels as path strokes, with an invisible
companion `<text opacity="0">R7</text>` at the same coordinates for
accessibility. We use those invisible text elements as anchors:

  - For each `<text ...>REF</text>` matching `[A-Z]+\\d+`, prepend a
    transparent `<rect data-ref="REF">` centered on the label with
    pointer-events: all so a click hits it.

The site's WiringSection installs a click listener that maps `data-ref`
to a BOM row highlight + scroll. Idempotent — skips files already annotated.
"""
import re
import sys
from pathlib import Path

REFDES = re.compile(r'^[A-Z]+\d+$')
TEXT_RE = re.compile(
    r'<text\s+x="([-\d.]+)"\s+y="([-\d.]+)"\s+'
    r'textLength="([-\d.]+)"\s+font-size="([-\d.]+)"[^>]*>([^<]+)</text>'
)
ANNOTATED_MARK = "<!-- annotate_schematic_svg: refs -->"


def annotate(svg_text: str, force: bool = False) -> tuple[str, int]:
    if ANNOTATED_MARK in svg_text:
        if not force:
            return svg_text, 0
        # Strip prior annotation: the <style> + marker, plus all sch-ref-target rects
        svg_text = re.sub(r'<style>[^<]*sch-ref-target[^<]*</style><!--[^>]*-->', '', svg_text)
        svg_text = re.sub(r'<rect class="sch-ref-target"[^/]*/>', '', svg_text)

    seen: set[tuple[str, str, str]] = set()  # (ref, x, y) dedupe
    inserts: list[tuple[int, str]] = []
    for m in TEXT_RE.finditer(svg_text):
        x, y, tlen, fsize, text = m.groups()
        text = text.strip()
        if not REFDES.match(text):
            continue
        key = (text, x, y)
        if key in seen:
            continue
        seen.add(key)
        # Click target sized 4× the visible label (works for both R0402 + IC bodies)
        cw = float(tlen) * 4.0 + 4.0
        ch = float(fsize) * 4.0 + 4.0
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

    if not inserts:
        return svg_text, 0

    # Insert in reverse so offsets remain valid
    parts: list[str] = []
    last = 0
    for pos, rect in inserts:
        parts.append(svg_text[last:pos])
        parts.append(rect)
        last = pos
    parts.append(svg_text[last:])
    out = "".join(parts)

    # Also drop a stylesheet so highlighted refs are visible.
    # `.sch-ref-self` = ref the cursor is over (yellow). `.sch-ref-peer` = a
    # ref that shares at least one net with the hovered ref (cyan tint).
    style = (
        '<style>'
        '.sch-ref-target { transition: fill 0.12s, stroke 0.12s; }'
        '.sch-ref-target:hover, .sch-ref-target.sch-ref-self {'
        '  fill: #ffeb3b !important; fill-opacity: 0.32 !important;'
        '  stroke: #ffeb3b; stroke-opacity: 0.6; stroke-width: 0.5;'
        '}'
        '.sch-ref-target.sch-ref-peer {'
        '  fill: #6cf !important; fill-opacity: 0.22 !important;'
        '  stroke: #6cf; stroke-opacity: 0.5; stroke-width: 0.4;'
        '}'
        '</style>'
    )
    # Inject after opening <svg ...> tag
    out = re.sub(r'(<svg[^>]*>)', r'\1' + style + ANNOTATED_MARK, out, count=1)
    return out, len(inserts)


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
        new_text, n = annotate(text, force=force)
        if n > 0:
            svg_path.write_text(new_text)
            total_refs += n
            total_files += 1
            print(f"  annotated {svg_path.name}: {n} refs")
    print(f"annotate_schematic_svg: tagged {total_refs} refdes targets across {total_files}/{len(targets)} files")


if __name__ == "__main__":
    main()

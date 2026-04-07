# Dog-Bone BGA Fanout + Clearance Fix — Design Spec

**Goal:** Replace unmanufacturable via-in-pad fanout with JLCPCB-compatible dog-bone fanout, and fix the 0.1mm→0.15mm clearance mismatch.

**Why:** Current 0.2mm/0.1mm via-in-pad is below JLCPCB minimum (0.45mm/0.2mm). Through-hole vias have copper on all layers, breaking layer-aware escape. Router clearance (0.1mm) doesn't match KiCad DRC (0.15mm), causing false-pass shorts.

---

## Dog-Bone Fanout Geometry

For the TC358743 csBGA-64 (8x8, 0.5mm pitch, 5mm body):

### Via Specifications (JLCPCB-compatible)
- Pad: 0.45mm, Drill: 0.2mm (JLCPCB 4-layer minimum)
- Annular ring: (0.45 - 0.2) / 2 = 0.125mm (above 0.1mm JLCPCB min)
- Via clearance from BGA pad: 0.15mm minimum

### Outer 2 Rows (Rows A-B top, G-H bottom, Cols 1-2 left, 7-8 right)

**Strategy: Escape directly on F.Cu, dog-bone via at body edge.**

- Trace routes between adjacent BGA pads on F.Cu
- BGA pad diameter: 0.25mm (per footprint). Gap between pads: 0.5 - 0.25 = 0.25mm
- Trace width: 0.15mm fits in 0.25mm gap with 0.05mm clearance/side
- BUT: 0.05mm < 0.15mm JLCPCB clearance. Need 0.1mm trace for 0.075mm clearance/side. Still < 0.15mm.
- **Correct approach**: use 0.1mm trace width for BGA fanout. Clearance = (0.25 - 0.1) / 2 = 0.075mm. This is below 0.15mm DRC.
- **Alternative**: outer row pads at the perimeter have one side open (no adjacent pad). Route trace outward away from adjacent pads, not between them. Dog-bone via placed in the open direction: perpendicular to the nearest edge, outside the BGA body.

Dog-bone geometry for perimeter pins:
```
Pad center → 45° stub (0.25mm diagonal) → dog-bone via
```
The via is offset from the pad center by `pad_radius + via_clearance + via_pad_radius`:
- 0.125 + 0.15 + 0.225 = 0.5mm minimum offset
- At 0.5mm pitch, this places the via between the current pad row and the next inward row

### Inner Rows (Rows C-F, Cols 3-6)

**Strategy: Dog-bone via between pads, escape on B.Cu.**

For inner pins, the via must be placed adjacent to the pad. The standard dog-bone offset is diagonal (45°) toward the nearest corner between four pads:
```
Via center at: pad + (pitch/2, pitch/2) rotated toward nearest BGA edge
```

At 0.5mm pitch, the diagonal center is 0.5mm × √2 / 2 = 0.354mm from pad center. Via pad = 0.45mm (radius 0.225mm). Distance from via edge to pad center: 0.354 - 0.225 = 0.129mm. Pad radius = 0.125mm. Gap = 0.129 - 0.125 = 0.004mm — **essentially zero clearance**.

**This means standard diagonal dog-bone ALSO doesn't fit at 0.5mm pitch with 0.45mm vias.**

### Revised Strategy: Staggered Dog-Bone

Place vias on alternating rows — only every OTHER inner row gets dog-bone vias. The remaining rows escape through the channels freed by having no via in the adjacent row.

For an 8x8 BGA:
- Row A (outer): escape outward on F.Cu, via at body edge
- Row B (outer): escape outward on F.Cu, via at body edge
- Row C: dog-bone via between rows B-C (in the channel), escape on B.Cu
- Row D: no dog-bone — escape trace passes between row C's vias on B.Cu
- Row E: dog-bone via between rows E-F, escape on B.Cu
- Row F: no dog-bone — escape on B.Cu through row E's via channels
- Row G (outer): escape outward on F.Cu
- Row H (outer): escape outward on F.Cu

This gives 2 rows per signal layer: rows A+B on F.Cu, rows C+D on B.Cu via row C's dog-bones, rows E+F on B.Cu via row E's dog-bones, rows G+H on F.Cu.

### Channel Width with Staggered Dog-Bone

Dog-bone via placed at row midpoint: y = (row_C + row_D) / 2 = pad_y + pitch/2
Channel for row D escape: pitch - via_pad/2 = 0.5 - 0.225 = 0.275mm
Trace (0.1mm) clearance: (0.275 - 0.1) / 2 = 0.0875mm — below 0.15mm DRC.

**At 0.5mm pitch with 0.45mm vias, the geometry is too tight for JLCPCB 0.15mm clearance.**

### Final Strategy: Larger Escape Radius

Place dog-bone vias OUTSIDE the BGA body entirely (like current escape vias). Each signal pin gets a short trace stub from the pad to a via outside the courtyard. The via is placed with enough spacing from adjacent vias.

- Courtyard radius: 3.0mm (5mm body / 2 + 0.5mm margin)
- Escape via placement: at courtyard edge, spaced at pitch along the edge
- At the courtyard boundary, the 8 pins per side spread over 3.5mm (7 × 0.5mm)
- 8 vias of 0.45mm diameter need: 8 × 0.45mm + 7 × 0.15mm clearance = 4.65mm
- Available space at courtyard edge: ~3.5mm + 2×margin = ~5mm — fits!

This is essentially what we already do, but with JLCPCB-compatible via sizes. The escape traces are longer but manufacturable.

---

## Clearance Fix

Change router clearance from 0.1mm to 0.15mm to match KiCad DRC:
- `crates/router/src/router.rs`: `clearance: 0.15`
- This affects pad blocking radius, trace spacing, via clearance
- Some nets may fail to route (tighter spacing), but DRC results will be honest

---

## Implementation

1. Update `bga_fanout.rs`:
   - Remove via-in-pad (no VIP at pad center)
   - All signal pins: short escape trace from pad to via OUTSIDE courtyard
   - Via size: 0.45mm pad / 0.2mm drill
   - Escape vias spaced with 0.15mm clearance from each other
   - Edge pins: escape on F.Cu
   - Inner pins: escape on B.Cu (via 2-coloring)
   - Keep 45° channel routing for escape traces

2. Update `router.rs`:
   - `clearance: 0.15` (match KiCad DRC)

3. Update GND/power via-in-pad:
   - These are also through-hole at JLCPCB
   - Via size: 0.45mm/0.2mm
   - Still placed at pad center (acceptable for GND/power — they connect to planes)

---

## Success Criteria

- 0 DRC shorts from BGA fanout
- All vias >= 0.45mm pad / 0.2mm drill
- Router clearance matches KiCad DRC (0.15mm)
- 96+ tests passing

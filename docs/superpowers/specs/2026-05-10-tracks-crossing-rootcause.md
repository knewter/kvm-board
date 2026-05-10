# tracks_crossing root cause — DRC export emits Phase 3 global-route segments

**Date**: 2026-05-10
**Status**: Diagnostic complete; fix is a 5-line change in `crates/pcb-detailed-router/src/drc.rs`.
**Triggered by**: Phase 4.9 kvm bench reporting 1561 `tracks_crossing` violations (43% of round-0 "other" DRC noise).

## Symptom

`kicad-cli pcb drc` on the round-0 export reports 1561 violations of type
`tracks_crossing`. Every violation has the same shape: two `Track [NET_X]
on F.Cu, length 1.0000 mm` items at adjacent half-integer coordinates.

Sample (round-0.drc.json):

```json
{
  "type": "tracks_crossing",
  "items": [
    {"description": "Track [+5V] on F.Cu, length 1.0000 mm", "pos": {"x": 64.5, "y": 36.5}},
    {"description": "Track [+3V3] on F.Cu, length 1.0000 mm", "pos": {"x": 63.5, "y": 36.5}}
  ]
}
```

If our router were genuinely placing two power-net tracks crossing on F.Cu
that'd be a serious bug. It is not. These are Phase 3 global-route gcells
being exported as physical tracks.

## Evidence

`grep "(segment" round-0.kicad_pcb` returns 3509 segments. Length distribution:

| Length (mm) | Count |
|---|---|
| 1.0 | **3052** (87%) |
| 0.0–0.5 | 175 |
| 1.3–32.0 | 282 |

Sample 1.0mm segments — every endpoint is a half-integer:

```
(segment (start 55.5 17.5) (end 56.5 17.5) ... (net 1))
(segment (start 56.5 17.5) (end 57.5 17.5) ... (net 1))
(segment (start 55.5 17.5) (end 55.5 18.5) ... (net 1))
```

That's the canonical signature of a Phase 3 global-route gcell:
`Phase3GlobalRouteStage::new` defaults `gcell_pitch_mm: 1.0`, and
`crates/pcb-global-router/src/commit.rs` writes one
`WorldObject::Track { polyline: [a, b], width: 0.15 }` per
adjacent gcell-pair on the global route, with `e.source = Stage::GlobalRoute`.

Phase 4 detailed router writes its OWN tracks via
`crates/pcb-detailed-router/src/result_to_world.rs::apply_result_to_world`
with `e.source = Stage::DetailedRoute`. **It does not remove Phase 3's
GlobalRoute tracks before writing.** Both coexist in the world.

The DRC exporter at `crates/pcb-detailed-router/src/drc.rs:674-686`:

```rust
fn write_tracks(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        if let WorldObject::Track { net, layer, polyline, width } = &entry.object {
            // ... emit segment ...
        }
    }
}
```

Walks every Track regardless of `entry.source`. Result: 3052 ghost gcell
segments + 457 real detailed-route segments are both written to the
.kicad_pcb. KiCad sees overlapping geometry on F.Cu as
`tracks_crossing`.

## Why each crossing is two POWER nets

The 1mm-gcell global router's solutions for power nets (+5V, +3V3, +1V2)
overlap because power nets often need to fan out to many components on
F.Cu. Their global routes share gcells. KiCad's `tracks_crossing` check
reports each shared-gcell pair as a violation.

This isn't a real PCB bug — power-net global-route overlaps ARE expected
because Phase 4 will resolve them via vias to plane layers. It's only
a **DRC export** issue.

## Fix

Add a `Stage` filter to `write_tracks`:

```rust
use pcb_world::Stage;

fn write_tracks(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        // Only emit physical tracks (Phase 2 escape stubs + Phase 4 detailed
        // routes). Phase 3 global-route gcells are routing INTENT, not physical
        // copper, and emitting them confuses kicad-cli into reporting
        // power-net gcell overlaps as tracks_crossing.
        if !matches!(entry.source, Stage::Escape | Stage::DetailedRoute) {
            continue;
        }
        if let WorldObject::Track { net, layer, polyline, width } = &entry.object {
            // ... existing emit ...
        }
    }
}
```

Same fix should apply in `crates/pcb-engine/src/kicad_export.rs::write_tracks`
(the in-tree `kicad_pipeline` exporter that produces the routed PCB
`hardware/kvm-carrier.kicad_pcb`). Currently both files have the same
all-track export.

## Predicted impact

- kvm round-0 `tracks_crossing` count: 1561 → ~0
- kvm round-0 `other_raw` count: 3599 → ~2038 (still above the spec's
  `<300` gate; remaining ~2000 are board-default-rule mismatches +
  silkscreen-on-copper, addressed by Phase 4.9.7).

After Phase 4.9.7 + this fix, `other_raw` should land around ~300-500.

## Scope

This finding belongs in Phase 4.9.7 (exporter completeness) rather than
a separate Phase 4.10 — same exporter file, same kind of fix. The Phase
4.10 candidate task (#121) can be closed as "diagnostic complete; fix
folded into 4.9.7".

## Risks

- **Are there cases where Phase 3 global-route should be physically
  exported?** No. KiCad's DRC and any visual rendering wants final
  physical tracks. Phase 3 output is internal routing intent.
- **Phase 5 shrink loop**: it runs Phase 1+2+3+4 inside its iteration and
  re-evaluates. The DRC noise reduction would help Phase 5's coverage
  signal, not hurt it.
- **Tests**: existing `tests/drc_export_test.rs` and
  `synthetic_diff_pair_smoke_test.rs` should be updated to assert that
  GlobalRoute-stage tracks are NOT in the export. New unit test in
  `drc_export_test.rs`:
  ```rust
  #[test]
  fn drc_export_skips_global_route_tracks() {
      // Insert a Track with Stage::GlobalRoute; insert a Track with
      // Stage::DetailedRoute; assert only the detailed track lands in
      // the export string.
  }
  ```

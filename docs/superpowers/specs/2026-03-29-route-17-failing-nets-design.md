# Route 17 Failing Nets — Design Spec

**Date:** 2026-03-29
**Status:** Approved
**Input:** `hardware/kvm-carrier-fanout.kicad_pcb` (76% routed, 17 nets failing)
**Output:** `hardware/kvm-carrier-routed.kicad_pcb` (100% routed, DRC clean)

## Current State

- Analytical placer converged: WL=1.92M um, overflow 0.24, 1 violation
- BGA fanout: 42/50 U5 pads escaped (72 tracks, 21 vias)
- A* routing: 76% complete on F.Cu/B.Cu
- Board: 110x92mm, 4-layer (F.Cu signal, In1.Cu GND plane, In2.Cu +3V3 plane, B.Cu signal)

## 17 Failing Nets by Category

### Category 1: BGA non-escape nets (4 nets) — handle separately
| Net | Type | Fix |
|-----|------|-----|
| +1V2 | Power rail | Copper zone on inner layer |
| AVDD33_FILT | Analog filter cap | Short stub via route.py |
| BIASDA_FILT | Bias DAC filter cap | Short stub via route.py |
| PLLFILT | PLL filter cap | Short stub via route.py |

### Category 2: BGA escape failures (4 nets) — re-run fanout
| Net | Type |
|-----|------|
| HDMICP | HDMI clock positive |
| HDMID0N | HDMI data 0 negative |
| HDMID1P | HDMI data 1 positive |
| CSI_CKP | CSI clock positive |

### Category 3: CSI differential pairs (6 nets = 3 pairs)
| Pair | Nets | Path |
|------|------|------|
| CSI clock | CSI_CKP / CSI_CKN | U5 -> J10, ~30mm |
| CSI data 0 | CSI_D0P / CSI_D0N | U5 -> J10, ~30mm |
| CSI data 1 | CSI_D1P / CSI_D1N | U5 -> J10, ~30mm |

Note: CSI_CKP is in both Category 2 (fanout) and Category 3 (diff pair). Fanout must complete first.

### Category 4: Ethernet differential pairs (4 nets = 2 pairs)
| Pair | Nets | Path |
|------|------|------|
| ETH TX | ETH_TXP / ETH_TXN | U5 -> J9, ~70mm |
| ETH RX | ETH_RXP / ETH_RXN | U5 -> J9, ~70mm |

### Category 5: HDMI control signals (3 nets)
| Net | Type | Path |
|-----|------|------|
| DDC_SDA | I2C data (100kHz) | J6 -> U5 |
| DDC_SCL | I2C clock (100kHz) | J6 -> U5 |
| HPD | Hot Plug Detect (DC) | J6 -> U5 |

## Execution Plan — 6 Phases

### Phase 1: Separate non-escape nets (4 nets)

**+1V2 copper zone:**
- Create zone on In1.Cu (GND plane has +1V2 pads) or a small carved region
- Actually: In2.Cu is +3V3, In1.Cu is GND. Neither is +1V2. Need a small +1V2 pour on In1.Cu covering the U5 BGA area only, with clearance from GND plane.
- Use kipy to create zone programmatically, then refill

**Filter nets (AVDD33_FILT, BIASDA_FILT, PLLFILT):**
- These connect BGA pad to nearby passive (filter cap/resistor)
- Check pad-to-pad distance — likely <5mm
- Route with `route.py` as single-ended nets: `--nets AVDD33_FILT BIASDA_FILT PLLFILT`
- May need via to B.Cu if F.Cu path blocked by existing fanout traces

### Phase 2: Re-run BGA fanout for 4 signal nets

Command:
```
uv run bga_fanout.py hardware/kvm-carrier-fanout.kicad_pcb \
  -o hardware/kvm-carrier-fanout.kicad_pcb \
  --component U5 \
  --nets HDMICP HDMID0N HDMID1P CSI_CKP \
  --primary-escape vertical \
  --rebalance-escape \
  --check-for-previous \
  --layers F.Cu B.Cu \
  --track-width 0.2 \
  --clearance 0.15
```

**Fallback if vertical escape fails:** Retry with `--track-width 0.15 --clearance 0.10`

### Phase 3: Route CSI differential pairs (3 pairs)

For each pair (clock first, then data):
```
uv run route_diff.py hardware/kvm-carrier-fanout.kicad_pcb \
  -o hardware/kvm-carrier-routed.kicad_pcb \
  --nets CSI_CKP CSI_CKN \
  --layers F.Cu B.Cu \
  --max-ripup 5 \
  --diff-pair-gap 0.15 \
  --length-match-tolerance 0.5
```

Repeat for CSI_D0P/D0N, CSI_D1P/D1N. Each run uses the previous output as input.

### Phase 4: Route Ethernet differential pairs (2 pairs)

```
uv run route_diff.py <input> \
  --nets ETH_TXP ETH_TXN \
  --layers F.Cu B.Cu \
  --max-ripup 5 \
  --diff-pair-gap 0.15 \
  --length-match-tolerance 1.0
```

Repeat for ETH_RXP/RXN. Ethernet is more tolerant on length matching (1.0mm vs 0.5mm for CSI).

### Phase 5: Route HDMI control signals (3 nets)

**Primary:** A* router on F.Cu/B.Cu
```
uv run route.py <input> \
  -o hardware/kvm-carrier-routed.kicad_pcb \
  --nets DDC_SDA DDC_SCL HPD \
  --max-ripup 3
```

**Fallback:** If A* fails, route on In1.Cu with vias at endpoints. DDC is 100kHz I2C, HPD is DC — plane cuts negligible.

### Phase 6: Validate

1. `kicad-cli pcb drc hardware/kvm-carrier-routed.kicad_pcb` — 0 unconnected, 0 violations
2. Verify diff pair length matching (check route_diff.py output logs)
3. `kicad-cli pcb render` for visual inspection

## Success Criteria

- 0 unconnected nets
- All CSI diff pairs length-matched within 0.5mm
- All Ethernet diff pairs length-matched within 1.0mm
- Clean DRC (0 violations or only pre-existing waived)
- No manual KiCad steps — fully scripted pipeline

## Risks and Fallbacks

| Risk | Likelihood | Fallback |
|------|-----------|----------|
| Vertical BGA escape still fails for some pads | Medium | Reduced track width (0.15mm/0.10mm) |
| Ethernet can't find corridor through module headers | Medium | Let route_diff.py rip-up competing traces |
| +1V2 zone on In1.Cu disrupts GND plane return paths | Low | Small zone with generous clearance; only covers U5 area |
| HDMI control A* fails even after diff pairs routed | Low | Inner layer routing with vias |

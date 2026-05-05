#!/usr/bin/env bash
# Render a .kicad_pcb to a target site/public/<slug>/ directory.
#
# Usage: render_to.sh <pcb_path> <site_dir> <slug>
# Example: render_to.sh hardware/design/door-sec/door-sec.kicad_pcb site/public/door-sec door-sec
#
# Produces: pcb-3d-{top,bottom}.png, pcb-{top,bottom,all-layers}.svg,
#           layer-{fcu,bcu,fsilk,bsilk,edge}.svg, drc-results.json, <slug>.glb

set -euo pipefail

# Make 3D model lookups deterministic across machines.
export KICAD9_3DMODEL_DIR="${KICAD9_3DMODEL_DIR:-/usr/share/kicad/3dmodels}"
# Project-bundled STEP models that aren't shipped with KiCad.
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
export KVM_LOCAL_3DMODEL_DIR="${KVM_LOCAL_3DMODEL_DIR:-$SCRIPT_DIR/../../hardware/3dmodels}"

PCB="$1"
SITE="$2"
SLUG="$3"

mkdir -p "$SITE"

if [[ ! -f "$PCB" ]]; then
  echo "PCB not found: $PCB" >&2
  exit 1
fi

echo "Rendering 3D PNGs..."
kicad-cli pcb render "$PCB" -o "$SITE/pcb-3d-top.png" --width 1600 --height 900 --side top --background opaque --quality basic
kicad-cli pcb render "$PCB" -o "$SITE/pcb-3d-bottom.png" --width 1600 --height 900 --side bottom --background opaque --quality basic

echo "Exporting SVG layer views..."
kicad-cli pcb export svg "$PCB" -o "$SITE/pcb-top.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers F.Cu,F.SilkS,F.Mask,Edge.Cuts --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/pcb-bottom.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers B.Cu,B.SilkS,B.Mask,Edge.Cuts --mirror --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/pcb-all-layers.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers F.Cu,B.Cu,F.SilkS,B.SilkS,Edge.Cuts --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/layer-fcu.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers F.Cu,Edge.Cuts --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/layer-bcu.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers B.Cu,Edge.Cuts --mirror --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/layer-fsilk.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers F.SilkS,Edge.Cuts --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/layer-bsilk.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers B.SilkS,Edge.Cuts --mirror --check-zones
kicad-cli pcb export svg "$PCB" -o "$SITE/layer-edge.svg" --mode-single --page-size-mode 2 --fit-page-to-board --exclude-drawing-sheet --layers Edge.Cuts --check-zones

echo "Exporting GLB..."
kicad-cli pcb export glb "$PCB" -o "$SITE/${SLUG}.glb" --include-tracks --include-pads --include-zones --include-silkscreen --include-soldermask --include-inner-copper --subst-models --cut-vias-in-body || echo "  warn: GLB export failed (kicad-cli version?)"

echo "Running DRC..."
kicad-cli pcb drc "$PCB" -o "$SITE/drc-results.json" --format json --refill-zones --severity-error --severity-warning --schematic-parity --units mm || echo "  warn: DRC reported violations"

echo "done -> $SITE"

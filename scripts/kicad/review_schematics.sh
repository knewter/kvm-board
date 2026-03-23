#!/bin/bash
# Regenerate schematics, export SVGs, convert to PNGs, serve for review.
# Usage: ./review_schematics.sh [sheet_name]
#   No args = all sheets. With arg = just that sheet.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
KICLI="flatpak run --user --branch=beta --filesystem=$ROOT --command=kicad-cli org.kicad.KiCad"
EXPORT_DIR="$ROOT/hardware/exports"
PNG_DIR="/tmp/kvm-sch-review"

ALL_SHEETS="power-supply hdmi-capture usb-hub milkv-duos esp32-s3 atx-control connectors"
SHEETS="${1:-$ALL_SHEETS}"

mkdir -p "$EXPORT_DIR" "$PNG_DIR"

# Step 1: Regenerate
echo "=== Generating schematics ==="
python3 "$ROOT/scripts/kicad/gen_schematics.py" 2>&1 | grep -E "Written|Done|Error"

# Step 2: ERC
echo ""
echo "=== Running ERC ==="
$KICLI sch erc "$ROOT/hardware/kvm-carrier.kicad_sch" 2>&1
echo ""
grep -oP '\[.*?\]' "$ROOT/kvm-carrier-erc.rpt" 2>/dev/null | sort | uniq -c | sort -rn | head -10

# Step 3: Export SVGs + convert PNGs
echo ""
echo "=== Exporting SVGs ==="
for sheet in $SHEETS; do
  $KICLI sch export svg "$ROOT/hardware/${sheet}.kicad_sch" -o "$EXPORT_DIR/" 2>/dev/null
  SVG="$EXPORT_DIR/${sheet}.svg"
  [ -f "$SVG" ] || SVG="$EXPORT_DIR/${sheet}.svg/${sheet}.svg"
  if [ -f "$SVG" ]; then
    python3 -c "import cairosvg; cairosvg.svg2png(url='$SVG', write_to='$PNG_DIR/${sheet}.png', output_width=2400)" 2>/dev/null
    echo "  $sheet ✓"
  else
    echo "  $sheet ✗ (no SVG)"
  fi
done

# Step 4: Build HTML review page
cat > "$PNG_DIR/index.html" << 'HTMLEOF'
<!DOCTYPE html>
<html><head><title>KVM Board Schematic Review</title>
<style>
body { background: #1a1a2e; color: #e0e0e0; font-family: monospace; margin: 20px; }
h1 { color: #00d4ff; }
h2 { color: #ffaa00; margin-top: 40px; }
img { max-width: 100%; border: 1px solid #333; margin: 10px 0; background: white; }
.sheet { margin-bottom: 60px; }
</style></head><body>
<h1>KVM Board Schematic Review</h1>
HTMLEOF

for sheet in $SHEETS; do
  if [ -f "$PNG_DIR/${sheet}.png" ]; then
    echo "<div class='sheet'><h2>${sheet}</h2><img src='${sheet}.png' /></div>" >> "$PNG_DIR/index.html"
  fi
done

echo "</body></html>" >> "$PNG_DIR/index.html"

echo ""
echo "=== Review ready ==="
echo "View: npx agent-browser open file://$PNG_DIR/index.html"
echo "PNGs: $PNG_DIR/"

#!/usr/bin/env bash
# Capture KVM UI screenshots for the marketing site / docs.
# Requires: mise run kvmd:dev running, npx agent-browser available.
# Output: docs/screenshots/{theme}/kvm-desktop.png  (per-theme)
#         docs/screenshots/kvm-theme-picker.png      (once, catppuccin)
#         docs/screenshots/kvm-media-modal.png       (once, catppuccin)
#         docs/screenshots/kvm-paste-modal.png       (once, catppuccin)
#         docs/screenshots/kvm-mobile.png            (once, catppuccin)
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/docs/screenshots"
mkdir -p "$OUT"

# All 17 themes
THEMES=(
  catppuccin
  catppuccin-latte
  ethereal
  everforest
  gruvbox
  hackerman
  kanagawa
  matte-black
  miasma
  nord
  osaka-jade
  ristretto
  rose-pine
  tokyo-night
  vantablack
  flexoki-light
  white
)

# Detect which port the dev server is on
PORT=""
for p in 4321 4322 4323; do
  if curl -s -o /dev/null -w "%{http_code}" "http://localhost:$p/" 2>/dev/null | grep -q 200; then
    PORT=$p
    break
  fi
done

# Fall back to production
if [ -z "$PORT" ]; then
  if curl -s -o /dev/null -w "%{http_code}" "http://localhost:8080/" 2>/dev/null | grep -q 200; then
    PORT=8080
  else
    echo "ERROR: No KVM UI running. Start with: mise run kvmd:dev" >&2
    exit 1
  fi
fi

URL="http://localhost:$PORT"
echo "Capturing from $URL"

# Helper: run JS in browser
run() {
  npx agent-browser eval "$1" 2>/dev/null
}

# ── Per-theme desktop screenshots (1440x900) ──

echo "Per-theme desktop screenshots..."
for theme in "${THEMES[@]}"; do
  echo "  theme: $theme..."
  mkdir -p "$OUT/$theme"
  npx agent-browser close 2>/dev/null || true
  npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
  sleep 3
  run "document.documentElement.setAttribute('data-theme', '$theme')"
  sleep 1
  npx agent-browser screenshot "$OUT/$theme/kvm-desktop.png" 2>/dev/null
  npx agent-browser close 2>/dev/null
done

# ── Modals and special views — captured once in catppuccin ──

echo "Theme picker modal..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.documentElement.setAttribute('data-theme', 'catppuccin')"
sleep 1
run "document.getElementById('btn-theme')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-theme-picker.png" 2>/dev/null
npx agent-browser close 2>/dev/null

echo "Media modal..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.documentElement.setAttribute('data-theme', 'catppuccin')"
sleep 1
run "document.getElementById('btn-media')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-media-modal.png" 2>/dev/null
npx agent-browser close 2>/dev/null

echo "Paste modal..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.documentElement.setAttribute('data-theme', 'catppuccin')"
sleep 1
run "document.getElementById('btn-paste')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-paste-modal.png" 2>/dev/null
npx agent-browser close 2>/dev/null

echo "Mobile view..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 390x844 2>/dev/null
sleep 3
run "document.documentElement.setAttribute('data-theme', 'catppuccin')"
sleep 1
npx agent-browser screenshot "$OUT/kvm-mobile.png" 2>/dev/null
npx agent-browser close 2>/dev/null

echo ""
echo "Done! Screenshots saved to docs/screenshots/"
echo ""
echo "Per-theme desktops:"
for theme in "${THEMES[@]}"; do
  echo "  $OUT/$theme/kvm-desktop.png"
done
echo ""
echo "One-off shots:"
ls -1 "$OUT"/*.png 2>/dev/null | sed 's/^/  /' || true

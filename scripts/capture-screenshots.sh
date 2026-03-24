#!/usr/bin/env bash
# Capture KVM UI screenshots for the marketing site / docs.
# Requires: mise run kvmd:dev running, npx agent-browser available.
# Output: docs/screenshots/{theme}/{view}.png — all views × all themes
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/docs/screenshots"

THEMES=(
  catppuccin catppuccin-latte ethereal everforest gruvbox hackerman
  kanagawa matte-black miasma nord osaka-jade ristretto
  rose-pine tokyo-night vantablack flexoki-light white
)

# Views to capture per theme
VIEWS=(
  "desktop:1440x900:"
  "theme-picker:1440x900:document.getElementById('btn-theme')?.click()"
  "media-modal:1440x900:document.getElementById('btn-media')?.click()"
  "paste-modal:1440x900:document.getElementById('btn-paste')?.click()"
)

# Detect port
PORT=""
for p in 4321 4322 4323 8080; do
  if curl -s -o /dev/null -w "%{http_code}" "http://localhost:$p/" 2>/dev/null | grep -q 200; then
    PORT=$p; break
  fi
done
[ -z "$PORT" ] && echo "ERROR: No KVM UI running. Start with: mise run kvmd:dev" >&2 && exit 1

URL="http://localhost:$PORT"
echo "Capturing from $URL"

run() { npx agent-browser eval "$1" 2>/dev/null; }

for theme in "${THEMES[@]}"; do
  echo "Theme: $theme"
  mkdir -p "$OUT/$theme"

  for viewspec in "${VIEWS[@]}"; do
    IFS=: read -r name viewport action <<< "$viewspec"
    echo "  $name ($viewport)..."

    npx agent-browser close 2>/dev/null || true
    npx agent-browser open "$URL" --viewport "$viewport" 2>/dev/null
    sleep 3
    run "document.documentElement.setAttribute('data-theme', '$theme')"
    sleep 1
    [ -n "$action" ] && run "$action" && sleep 1
    npx agent-browser screenshot "$OUT/$theme/$name.png" 2>/dev/null
    npx agent-browser close 2>/dev/null
  done
done

echo ""
echo "Done! $(find "$OUT" -name '*.png' | wc -l) screenshots in docs/screenshots/"

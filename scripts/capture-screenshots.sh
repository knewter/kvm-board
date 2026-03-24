#!/usr/bin/env bash
# Capture KVM UI screenshots for the marketing site / docs.
# Requires: mise run kvmd:dev running, npx agent-browser available.
# Output: docs/screenshots/{theme}/{view}.png + copied to site/public/screenshots/
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/docs/screenshots"
SITE_OUT="$ROOT/site/public/screenshots"

THEMES=(
  catppuccin catppuccin-latte ethereal everforest gruvbox hackerman
  kanagawa matte-black miasma nord osaka-jade ristretto
  rose-pine tokyo-night vantablack flexoki-light white
)

VIEWS=(desktop theme-picker media-modal paste-modal)

# JS to open each modal
declare -A VIEW_ACTIONS
VIEW_ACTIONS[desktop]=""
VIEW_ACTIONS[theme-picker]="document.getElementById('btn-theme')?.click()"
VIEW_ACTIONS[media-modal]="document.getElementById('btn-media')?.click()"
VIEW_ACTIONS[paste-modal]="document.getElementById('btn-paste')?.click()"

# JS to close modals
CLOSE_MODALS="document.querySelectorAll('dialog[open]').forEach(d=>d.close())"

# Detect port
PORT=""
for p in 4321 4322 4323 8080; do
  curl -s -o /dev/null -w "%{http_code}" "http://localhost:$p/" 2>/dev/null | grep -q 200 && PORT=$p && break
done
[ -z "$PORT" ] && echo "ERROR: No KVM UI running." >&2 && exit 1

URL="http://localhost:$PORT"
echo "Capturing from $URL ($(( ${#THEMES[@]} * ${#VIEWS[@]} )) screenshots)"

run() { npx agent-browser eval "$1" 2>/dev/null; }

# Open browser ONCE
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 4

for theme in "${THEMES[@]}"; do
  echo -n "  $theme: "
  mkdir -p "$OUT/$theme" "$SITE_OUT/$theme"

  # Switch theme via JS (no page reload)
  run "document.documentElement.setAttribute('data-theme', '$theme')"
  sleep 0.5

  for view in "${VIEWS[@]}"; do
    echo -n "$view "

    # Close any open modals first
    run "$CLOSE_MODALS"
    sleep 0.3

    # Open modal if needed
    action="${VIEW_ACTIONS[$view]}"
    if [ -n "$action" ]; then
      run "$action"
      sleep 0.5
    fi

    # Capture
    npx agent-browser screenshot "$OUT/$theme/$view.png" 2>/dev/null

    # Close modal after capture
    [ -n "$action" ] && run "$CLOSE_MODALS" && sleep 0.2
  done
  echo ""

  # Copy to site
  cp "$OUT/$theme"/*.png "$SITE_OUT/$theme/"
done

npx agent-browser close 2>/dev/null
echo ""
echo "Done! $(find "$OUT" -name '*.png' | wc -l) screenshots captured and copied to site."

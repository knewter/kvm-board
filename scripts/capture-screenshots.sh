#!/usr/bin/env bash
# Capture KVM UI screenshots for the marketing site / docs.
# Requires: mise run kvmd:dev running, npx agent-browser available.
# Output: docs/screenshots/*.png
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/docs/screenshots"
mkdir -p "$OUT"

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

# Helper: screenshot with viewport size
capture() {
  local name="$1" width="$2" height="$3" wait="${4:-3}"
  echo "  $name (${width}x${height})..."
  npx agent-browser close 2>/dev/null || true
  npx agent-browser open "$URL" --viewport "${width}x${height}" 2>/dev/null
  sleep "$wait"
  npx agent-browser screenshot "$OUT/$name" 2>/dev/null
  npx agent-browser close 2>/dev/null
}

# Helper: run JS in browser
run() {
  npx agent-browser eval "$1" 2>/dev/null
}

# ── Desktop screenshots ──

echo "Desktop screenshots..."
capture "kvm-desktop-1920.png" 1920 1080 5
capture "kvm-desktop-1440.png" 1440 900 5

# ── Theme showcase ──

echo "Theme screenshots..."
for theme in catppuccin gruvbox tokyo-night nord; do
  npx agent-browser close 2>/dev/null || true
  npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
  sleep 3
  run "document.documentElement.setAttribute('data-theme', '$theme')"
  sleep 1
  npx agent-browser screenshot "$OUT/kvm-theme-$theme.png" 2>/dev/null
  npx agent-browser close 2>/dev/null
done

# ── Theme picker modal ──

echo "Theme picker..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.getElementById('btn-theme')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-theme-picker.png" 2>/dev/null
npx agent-browser close 2>/dev/null

# ── Media modal ──

echo "Media modal..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.getElementById('btn-media')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-media-modal.png" 2>/dev/null
npx agent-browser close 2>/dev/null

# ── Paste modal ──

echo "Paste modal..."
npx agent-browser close 2>/dev/null || true
npx agent-browser open "$URL" --viewport 1440x900 2>/dev/null
sleep 3
run "document.getElementById('btn-paste')?.click()"
sleep 1
npx agent-browser screenshot "$OUT/kvm-paste-modal.png" 2>/dev/null
npx agent-browser close 2>/dev/null

# ── Mobile ──

echo "Mobile screenshot..."
capture "kvm-mobile.png" 390 844 5

echo ""
echo "Done! Screenshots saved to docs/screenshots/"
ls -la "$OUT"

# KVM Control UI Redesign

## Overview

Replace the vanilla HTML/CSS/JS frontend with an Astro + Tailwind + DaisyUI build pipeline. Full-viewport single-toolbar layout inspired by USGC industrial-catalog functionalism and the omfreebdy design system. Supports all 17 omfreebdy themes.

## Design Aesthetic

See `docs/design-aesthetic.md` for the complete design language. Key constraints:

- JetBrains Mono everywhere, zero border-radius, uppercase tracked labels
- DaisyUI semantic tokens only — never hard-code colors
- USGC-inspired: utilitarian, information-dense, monochromatic within each theme

## Layout

Single toolbar at top, video fills remaining viewport height.

```
┌─────────────────────────────────────────────────────────────────────┐
│ KVM │ ● PWR  ○ HDD │ POWER  FORCE OFF  RESET │ ⌨ PASTE │ ⛶ │ ● │
├─────────────────────────────────────────────────────────────────────┤
│                                                                     │
│                         VIDEO FEED                                  │
│                   (fills remaining viewport)                        │
│                                                                     │
└─────────────────────────────────────────────────────────────────────┘
```

- Toolbar height: 36-40px. Video: `calc(100vh - toolbar height)`.
- Toolbar sections separated by 1px `base-300` vertical dividers.
- Fullscreen mode: toolbar auto-hides, reappears when mouse reaches top edge.
- Video aspect-ratio preserved, letterboxed with `base-100` background.
- When captured: subtle `primary` border glow on video container.

### Toolbar Sections (left to right)

1. **Brand:** "KVM" — bold, uppercase, tracked (0.12em), `base-content` color
2. **Status LEDs:** Power dot (`success` with glow when on), HDD dot (`warning` with glow when active), each with tiny uppercase label
3. **ATX Controls:** Power (`btn-primary btn-sm`), Force Off (`btn-error btn-sm`), Reset (`btn-warning btn-sm`)
4. **Tools:** Paste-as-keystrokes button, Screenshot button — collapse behind a menu icon on narrow viewports
5. **Fullscreen:** Expand/collapse icon toggle
6. **Connection:** Dot indicator (`success`/`error`) + uppercase status text

### Responsive Behavior

- Below ~900px: Tools section collapses into a dropdown menu
- Below ~600px: ATX button labels shorten (POWER → PWR, FORCE OFF → OFF, RESET → RST)
- LED labels hidden below ~500px (dots remain)

## Features

### KV-01 Video Stream

MJPEG stream from `/api/video/stream`. Fills viewport below toolbar. Aspect-ratio preserved via `object-fit: contain` on `base-100` background. When no video available, show centered placeholder text: "NO VIDEO — CONNECT HDMI" in tiny uppercase tracked type.

### KV-02 Keyboard/Mouse Capture

Click video to enter pointer lock. All keyboard and mouse events forwarded via WebSocket as HID commands. Esc releases capture. Visual feedback:
- Captured state: `primary` border on video container, status text in toolbar changes
- Uncaptured: subtle overlay prompt "Click to capture"

Existing `kvm.js` logic (KEY_MAP, modBits, mouse sensitivity) preserved and ported to TypeScript.

### KV-03 ATX Power Control

Three buttons in toolbar. POST to `/api/atx/power`, `/api/atx/power-long`, `/api/atx/reset`. LED indicators poll `GET /api/atx` every 2 seconds. Power LED uses `success` glow, HDD LED uses `warning` glow. Off state: `neutral` dot.

### KV-04 Paste as Keystrokes

Button in toolbar opens a DaisyUI modal (`dialog` element). Contains:
- Textarea for pasting text
- Delay input (ms between keystrokes, default 50ms)
- Send button

Types text character-by-character over WebSocket HID commands. Maps ASCII to USB HID keycodes including shift for uppercase/symbols. Closes modal on completion. Cancel button to abort mid-paste.

### KV-05 Screenshot Capture

Button in toolbar. Fetches `/api/video/snapshot` (single JPEG frame), triggers browser download as `kvm-screenshot-{timestamp}.jpg`.

### KV-06 Theme Switcher

Adapted from omfreebdy's `ThemeSelect.astro`. Small theme indicator in toolbar (or accessible via keyboard shortcut). Opens modal showing all 17 themes with color swatch previews. Applies via `data-theme` attribute on `<html>`. Persists to `localStorage` key `kvm-theme`. Default: `catppuccin`.

### KV-07 Fullscreen

Toolbar button enters fullscreen on the entire page. In fullscreen:
- Toolbar auto-hides after 2 seconds of no mouse movement
- Moving mouse to top 40px of screen reveals toolbar
- Pointer lock (capture) still works normally

### KV-08 Connection Status

WebSocket with exponential backoff reconnection (2s, 4s, 8s, max 30s; resets to 2s on successful connect). Toolbar indicator:
- Connected: `success` dot + "CONNECTED" text
- Disconnected: `error` dot + "DISCONNECTED" text (blinking animation)

## Build Pipeline

### Project Structure

```
software/kvmd/web/
├── astro.config.mjs
├── package.json
├── tsconfig.json
├── src/
│   ├── layouts/
│   │   └── Layout.astro           # <html>, font loading, theme init
│   ├── pages/
│   │   └── index.astro            # Single page: toolbar + video
│   ├── components/
│   │   ├── Toolbar.astro          # Top bar container
│   │   ├── VideoFeed.astro        # MJPEG stream + capture overlay
│   │   ├── AtxControls.astro      # Power/ForceOff/Reset buttons + LEDs
│   │   ├── PasteModal.astro       # Paste-as-keystrokes dialog
│   │   ├── ScreenshotBtn.astro    # Screenshot download button
│   │   └── ThemeSelect.astro      # Theme picker modal
│   ├── scripts/
│   │   ├── kvm.ts                 # WebSocket, HID keycodes, capture logic
│   │   ├── atx.ts                 # ATX polling + LED state management
│   │   └── paste.ts               # ASCII-to-HID keystroke injection
│   └── styles/
│       ├── global.css             # @import tailwindcss, JetBrains Mono, DaisyUI config
│       └── omfreebdy-themes.css   # Theme definitions (from omfreebdy)
├── public/                        # Static assets (favicon, etc.)
└── dist/                          # Astro build output
```

### Dependencies

```json
{
  "dependencies": {
    "astro": "^6.0",
    "@tailwindcss/vite": "^4.2",
    "tailwindcss": "^4.2",
    "daisyui": "^5.5"
  }
}
```

### Astro Config

```js
// astro.config.mjs
import { defineConfig } from 'astro/config';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  outDir: './dist',
  vite: {
    plugins: [tailwindcss()],
    server: {
      proxy: {
        '/api': 'http://localhost:8080',
        '/ws': { target: 'ws://localhost:8080', ws: true }
      }
    }
  }
});
```

### DaisyUI Config (in global.css)

```css
@import "tailwindcss";
@plugin "daisyui" {
  themes: false;
}
@import "./omfreebdy-themes.css";

:root {
  --rounded-box: 0;
  --rounded-btn: 0;
  --rounded-badge: 0;
}
```

### Dev Workflow

```bash
# Terminal 1: Backend
mise run kvmd:vm          # or kvmd:sim

# Terminal 2: Frontend dev server
cd software/kvmd/web && npm run dev
# Astro dev server on port 4321, proxies /api/* and /ws to :8080
```

### Production Build

```bash
cd software/kvmd/web && npm run build
# Output in web/dist/ — served by kvmd Python server
```

### mise Task

Add `kvmd:dev` task to `mise.toml` that runs both backend and frontend dev server together.

## Python Server Changes

Update `server.py` to serve from `web/dist/` instead of `web/`:

```python
WEB_DIR = Path(__file__).parent.parent / "web" / "dist"
```

Replace the existing `add_static("/static", ...)` route with a catch-all static file handler for `dist/` — Astro outputs hashed assets under `_astro/` rather than `/static/`. Use `aiohttp.web.static("/", WEB_DIR)` as a fallback route after all API routes.

Add fallback: if `dist/` doesn't exist, fall back to `web/` with the old `/static` route (for cases where someone hasn't built the frontend).

## Theme Integration

### Source

Copy from `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site/src/styles/omfreebdy-themes.css` and `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site/src/data/themes.json`.

### Application

- `<html data-theme="catppuccin">` attribute on page load
- ThemeSelect component reads `themes.json`, renders swatches
- Selection stored in `localStorage('kvm-theme')`
- On load: read localStorage, apply `data-theme`, default to `catppuccin`

### Available Themes (17)

**Dark (13):** catppuccin, ethereal, everforest, gruvbox, hackerman, kanagawa, matte-black, miasma, nord, osaka-jade, ristretto, tokyo-night, vantablack

**Light (4):** catppuccin-latte, flexoki-light, rose-pine, white

## Data Flow

```
Browser (Astro SPA)
  ├── GET /                     → index.html (from dist/)
  ├── GET /api/video/stream     → MJPEG stream
  ├── GET /api/video/snapshot   → Single JPEG frame
  ├── GET /api/atx              → { power_led: bool, hdd_led: bool }
  ├── POST /api/atx/power       → Short press
  ├── POST /api/atx/power-long  → Force off (4s hold)
  ├── POST /api/atx/reset       → Reset press
  └── WS /ws                    → Bidirectional HID commands
        ├── → { type: "key", keycode, modifier, state }
        ├── → { type: "mouse_move", dx, dy }
        ├── → { type: "mouse_button", buttons }
        └── → { type: "mouse_scroll", delta }
```

No new API endpoints needed. All existing endpoints remain unchanged.

## Testing

- Existing Python tests (`software/kvmd/tests/`) unaffected
- Manual browser testing with `mise run kvmd:vm` for full pipeline
- Verify all 17 themes render correctly
- Verify video capture + HID dispatch works identically to current implementation
- Verify paste-as-keystrokes produces correct HID sequences

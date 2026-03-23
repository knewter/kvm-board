# KVM Control UI Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the vanilla HTML/CSS/JS KVM frontend with an Astro + Tailwind + DaisyUI build pipeline featuring a full-viewport single-toolbar layout with 17 omfreebdy themes.

**Architecture:** Astro static site builds to `web/dist/`, served by the existing aiohttp backend. In dev mode, Astro's Vite server proxies `/api/*` and `/ws` to the kvmd backend on port 8080. Client-side TypeScript handles WebSocket HID dispatch, ATX polling, pointer lock capture, paste-as-keystrokes, and screenshot capture.

**Tech Stack:** Astro 6, Tailwind CSS 4, DaisyUI 5, TypeScript, aiohttp (backend unchanged except static serving path)

---

### Task 1: Scaffold Astro project with Tailwind + DaisyUI

**Files:**
- Create: `software/kvmd/web/package.json`
- Create: `software/kvmd/web/astro.config.mjs`
- Create: `software/kvmd/web/tsconfig.json`
- Create: `software/kvmd/web/src/styles/global.css`
- Create: `software/kvmd/web/src/styles/omfreebdy-themes.css`
- Create: `software/kvmd/web/src/data/themes.json`
- Create: `software/kvmd/web/src/layouts/Layout.astro`
- Create: `software/kvmd/web/src/pages/index.astro`
- Modify: `software/kvmd/web/.gitignore`

- [ ] **Step 1: Create package.json**

```json
{
  "name": "kvm-control",
  "type": "module",
  "private": true,
  "scripts": {
    "dev": "astro dev",
    "build": "astro build",
    "preview": "astro preview"
  },
  "dependencies": {
    "astro": "^6.0",
    "@tailwindcss/vite": "^4.2",
    "tailwindcss": "^4.2",
    "daisyui": "^5.5"
  }
}
```

- [ ] **Step 2: Create astro.config.mjs**

```js
import { defineConfig } from 'astro/config';
import tailwindcss from '@tailwindcss/vite';

export default defineConfig({
  outDir: './dist',
  vite: {
    plugins: [tailwindcss()],
    server: {
      proxy: {
        '/api': 'http://localhost:8080',
        '/ws': { target: 'ws://localhost:8080', ws: true },
      },
    },
  },
});
```

- [ ] **Step 3: Create tsconfig.json**

```json
{
  "extends": "astro/tsconfigs/strict",
  "compilerOptions": {
    "baseUrl": ".",
    "paths": {
      "@/*": ["src/*"]
    }
  }
}
```

- [ ] **Step 4: Create .gitignore**

```
node_modules/
dist/
.astro/
```

- [ ] **Step 5: Copy omfreebdy theme files**

Copy these files from the omfreebdy docs site into the Astro project:

- `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site/src/styles/omfreebdy-themes.css` → `software/kvmd/web/src/styles/omfreebdy-themes.css`
- `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site/src/data/themes.json` → `software/kvmd/web/src/data/themes.json`

- [ ] **Step 6: Create global.css**

```css
@import "tailwindcss";
@plugin "daisyui" {
  themes: false;
}
@import "./omfreebdy-themes.css";

@import url('https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@300;400;500;600;700;800&display=swap');

:root {
  --rounded-box: 0;
  --rounded-btn: 0;
  --rounded-badge: 0;
}

* {
  font-family: 'JetBrains Mono', ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
}

html, body {
  margin: 0;
  padding: 0;
  height: 100%;
  overflow: hidden;
}
```

- [ ] **Step 7: Create Layout.astro**

```astro
---
// Layout.astro — base HTML shell with theme init
---
<!DOCTYPE html>
<html lang="en" data-theme="catppuccin">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>KVM Control</title>
  <link rel="stylesheet" href="/src/styles/global.css" />
  <script is:inline>
    (function() {
      const theme = localStorage.getItem('kvm-theme') || 'catppuccin';
      document.documentElement.setAttribute('data-theme', theme);
    })();
  </script>
</head>
<body class="bg-base-100 text-base-content h-screen flex flex-col">
  <slot />
</body>
</html>
```

- [ ] **Step 8: Create minimal index.astro placeholder**

```astro
---
import Layout from '../layouts/Layout.astro';
---
<Layout>
  <div class="flex-1 flex items-center justify-center">
    <p class="text-xs uppercase tracking-[0.15em] opacity-50">KVM CONTROL</p>
  </div>
</Layout>
```

- [ ] **Step 9: Install dependencies and verify dev server starts**

Run: `cd software/kvmd/web && npm install && npm run dev`
Expected: Astro dev server starts on port 4321, page shows "KVM CONTROL" centered text.

- [ ] **Step 10: Verify build works**

Run: `cd software/kvmd/web && npm run build`
Expected: Build succeeds, `dist/` directory created with `index.html` and `_astro/` assets.

- [ ] **Step 11: Commit**

```bash
git add software/kvmd/web/package.json software/kvmd/web/astro.config.mjs software/kvmd/web/tsconfig.json software/kvmd/web/.gitignore software/kvmd/web/src/
git commit -m "feat(web): scaffold Astro + Tailwind + DaisyUI with omfreebdy themes"
```

---

### Task 2: WebSocket + HID dispatch (kvm.ts)

**Files:**
- Create: `software/kvmd/web/src/scripts/kvm.ts`

Port the existing `kvm.js` WebSocket, HID keycode map, modifier bit logic, and capture state management to TypeScript. This is the core client-side logic — everything else depends on it.

- [ ] **Step 1: Create kvm.ts with WebSocket and HID keycodes**

```typescript
// kvm.ts — WebSocket connection, HID keycode dispatch, capture state

// ---- HID keycode map (browser keyCode → USB HID) ----
export const KEY_MAP: Record<number, number> = {
  65:0x04,66:0x05,67:0x06,68:0x07,69:0x08,70:0x09,71:0x0A,72:0x0B,73:0x0C,74:0x0D,
  75:0x0E,76:0x0F,77:0x10,78:0x11,79:0x12,80:0x13,81:0x14,82:0x15,83:0x16,84:0x17,
  85:0x18,86:0x19,87:0x1A,88:0x1B,89:0x1C,90:0x1D,
  49:0x1E,50:0x1F,51:0x20,52:0x21,53:0x22,54:0x23,55:0x24,56:0x25,57:0x26,48:0x27,
  13:0x28,27:0x29,8:0x2A,9:0x2B,32:0x2C,
  189:0x2D,187:0x2E,219:0x2F,221:0x30,220:0x31,186:0x33,222:0x34,192:0x35,
  188:0x36,190:0x37,191:0x38,20:0x39,
  112:0x3A,113:0x3B,114:0x3C,115:0x3D,116:0x3E,117:0x3F,118:0x40,119:0x41,
  120:0x42,121:0x43,122:0x44,123:0x45,
  45:0x49,36:0x4A,33:0x4B,46:0x4C,35:0x4D,34:0x4E,
  39:0x4F,37:0x50,40:0x51,38:0x52,
};

export function modBits(e: KeyboardEvent): number {
  let m = 0;
  if (e.ctrlKey) m |= 0x01;
  if (e.shiftKey) m |= 0x02;
  if (e.altKey) m |= 0x04;
  if (e.metaKey) m |= 0x08;
  return m;
}

const MOUSE_SENSITIVITY = 0.5;

// ---- WebSocket ----
let ws: WebSocket | null = null;
let reconnectDelay = 2000;
const MAX_RECONNECT_DELAY = 30000;

type StatusCallback = (connected: boolean) => void;
let onStatusChange: StatusCallback | null = null;

export function setStatusCallback(cb: StatusCallback) {
  onStatusChange = cb;
}

export function wsConnect() {
  const host = location.hostname === '0.0.0.0' ? 'localhost' : location.hostname;
  ws = new WebSocket(`ws://${host}:${location.port}/ws`);

  ws.onopen = () => {
    reconnectDelay = 2000;
    onStatusChange?.(true);
  };

  ws.onclose = () => {
    onStatusChange?.(false);
    setTimeout(wsConnect, reconnectDelay);
    reconnectDelay = Math.min(reconnectDelay * 2, MAX_RECONNECT_DELAY);
  };

  ws.onerror = () => ws?.close();
}

export function wsSend(obj: Record<string, unknown>) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

// ---- Capture state ----
let captured = false;

export function isCaptured(): boolean {
  return captured;
}

export function startCapture(videoEl: HTMLElement) {
  captured = true;
  videoEl.classList.add('captured');
  videoEl.requestPointerLock();
}

export function stopCapture(videoEl: HTMLElement) {
  captured = false;
  videoEl.classList.remove('captured');
  if (document.pointerLockElement) document.exitPointerLock();
}

export function initCapture(videoEl: HTMLElement) {
  videoEl.addEventListener('click', () => startCapture(videoEl));

  document.addEventListener('pointerlockchange', () => {
    if (!document.pointerLockElement && captured) stopCapture(videoEl);
  });

  // Keyboard
  document.addEventListener('keydown', (e) => {
    if (!captured) return;
    if (e.key === 'Escape') { stopCapture(videoEl); return; }
    e.preventDefault();
    const hid = KEY_MAP[e.keyCode];
    if (hid) wsSend({ type: 'key', keycode: hid, modifier: modBits(e), state: true });
  });

  document.addEventListener('keyup', (e) => {
    if (!captured) return;
    e.preventDefault();
    const hid = KEY_MAP[e.keyCode];
    if (hid) wsSend({ type: 'key', keycode: hid, modifier: modBits(e), state: false });
  });

  // Mouse
  document.addEventListener('mousemove', (e) => {
    if (!captured) return;
    const dx = Math.round(e.movementX * MOUSE_SENSITIVITY);
    const dy = Math.round(e.movementY * MOUSE_SENSITIVITY);
    if (dx || dy) wsSend({ type: 'mouse_move', dx, dy });
  });

  document.addEventListener('mousedown', (e) => {
    if (!captured) return;
    e.preventDefault();
    wsSend({ type: 'mouse_button', buttons: e.buttons });
  });

  document.addEventListener('mouseup', (e) => {
    if (!captured) return;
    e.preventDefault();
    wsSend({ type: 'mouse_button', buttons: e.buttons });
  });

  document.addEventListener('wheel', (e) => {
    if (!captured) return;
    e.preventDefault();
    wsSend({ type: 'mouse_scroll', delta: e.deltaY > 0 ? 1 : -1 });
  }, { passive: false });

  document.addEventListener('contextmenu', (e) => { if (captured) e.preventDefault(); });
}
```

- [ ] **Step 2: Commit**

```bash
git add software/kvmd/web/src/scripts/kvm.ts
git commit -m "feat(web): port WebSocket + HID dispatch to TypeScript"
```

---

### Task 3: ATX polling module (atx.ts)

**Files:**
- Create: `software/kvmd/web/src/scripts/atx.ts`

- [ ] **Step 1: Create atx.ts**

```typescript
// atx.ts — ATX LED polling and power control

type LedCallback = (power: boolean, hdd: boolean) => void;
let onLedChange: LedCallback | null = null;
let pollInterval: ReturnType<typeof setInterval> | null = null;

export function setLedCallback(cb: LedCallback) {
  onLedChange = cb;
}

async function pollAtx() {
  try {
    const r = await fetch('/api/atx');
    if (r.ok) {
      const d = await r.json();
      onLedChange?.(d.power_led, d.hdd_led);
    }
  } catch (_) {}
}

export function startPolling(intervalMs = 2000) {
  pollAtx();
  pollInterval = setInterval(pollAtx, intervalMs);
}

export function stopPolling() {
  if (pollInterval) clearInterval(pollInterval);
}

export async function powerPress() {
  await fetch('/api/atx/power', { method: 'POST' });
}

export async function forceOff() {
  await fetch('/api/atx/power-long', { method: 'POST' });
}

export async function resetPress() {
  await fetch('/api/atx/reset', { method: 'POST' });
}
```

- [ ] **Step 2: Commit**

```bash
git add software/kvmd/web/src/scripts/atx.ts
git commit -m "feat(web): ATX polling and power control module"
```

---

### Task 4: Paste-as-keystrokes module (paste.ts)

**Files:**
- Create: `software/kvmd/web/src/scripts/paste.ts`

- [ ] **Step 1: Create paste.ts**

Maps ASCII characters to USB HID keycodes with shift modifiers and sends them one at a time over the WebSocket with configurable delay.

```typescript
// paste.ts — type text as HID keystrokes

import { wsSend } from './kvm';

// ASCII char → [keycode, needsShift]
const CHAR_MAP: Record<string, [number, boolean]> = {
  'a': [0x04, false], 'b': [0x05, false], 'c': [0x06, false], 'd': [0x07, false],
  'e': [0x08, false], 'f': [0x09, false], 'g': [0x0A, false], 'h': [0x0B, false],
  'i': [0x0C, false], 'j': [0x0D, false], 'k': [0x0E, false], 'l': [0x0F, false],
  'm': [0x10, false], 'n': [0x11, false], 'o': [0x12, false], 'p': [0x13, false],
  'q': [0x14, false], 'r': [0x15, false], 's': [0x16, false], 't': [0x17, false],
  'u': [0x18, false], 'v': [0x19, false], 'w': [0x1A, false], 'x': [0x1B, false],
  'y': [0x1C, false], 'z': [0x1D, false],
  '1': [0x1E, false], '2': [0x1F, false], '3': [0x20, false], '4': [0x21, false],
  '5': [0x22, false], '6': [0x23, false], '7': [0x24, false], '8': [0x25, false],
  '9': [0x26, false], '0': [0x27, false],
  '\n': [0x28, false], '\t': [0x2B, false], ' ': [0x2C, false],
  '-': [0x2D, false], '=': [0x2E, false], '[': [0x2F, false], ']': [0x30, false],
  '\\': [0x31, false], ';': [0x33, false], "'": [0x34, false], '`': [0x35, false],
  ',': [0x36, false], '.': [0x37, false], '/': [0x38, false],
  // Shifted
  'A': [0x04, true], 'B': [0x05, true], 'C': [0x06, true], 'D': [0x07, true],
  'E': [0x08, true], 'F': [0x09, true], 'G': [0x0A, true], 'H': [0x0B, true],
  'I': [0x0C, true], 'J': [0x0D, true], 'K': [0x0E, true], 'L': [0x0F, true],
  'M': [0x10, true], 'N': [0x11, true], 'O': [0x12, true], 'P': [0x13, true],
  'Q': [0x14, true], 'R': [0x15, true], 'S': [0x16, true], 'T': [0x17, true],
  'U': [0x18, true], 'V': [0x19, true], 'W': [0x1A, true], 'X': [0x1B, true],
  'Y': [0x1C, true], 'Z': [0x1D, true],
  '!': [0x1E, true], '@': [0x1F, true], '#': [0x20, true], '$': [0x21, true],
  '%': [0x22, true], '^': [0x23, true], '&': [0x24, true], '*': [0x25, true],
  '(': [0x26, true], ')': [0x27, true],
  '_': [0x2D, true], '+': [0x2E, true], '{': [0x2F, true], '}': [0x30, true],
  '|': [0x31, true], ':': [0x33, true], '"': [0x34, true], '~': [0x35, true],
  '<': [0x36, true], '>': [0x37, true], '?': [0x38, true],
};

let abortController: AbortController | null = null;

export function cancelPaste() {
  abortController?.abort();
}

export function isPasting(): boolean {
  return abortController !== null && !abortController.signal.aborted;
}

export async function pasteText(text: string, delayMs = 50): Promise<void> {
  abortController = new AbortController();
  const signal = abortController.signal;

  for (const char of text) {
    if (signal.aborted) break;

    const mapping = CHAR_MAP[char];
    if (!mapping) continue;

    const [keycode, shift] = mapping;
    const modifier = shift ? 0x02 : 0x00;

    wsSend({ type: 'key', keycode, modifier, state: true });
    await sleep(10);
    wsSend({ type: 'key', keycode, modifier, state: false });
    await sleep(delayMs);
  }

  abortController = null;
}

function sleep(ms: number): Promise<void> {
  return new Promise(resolve => setTimeout(resolve, ms));
}
```

- [ ] **Step 2: Commit**

```bash
git add software/kvmd/web/src/scripts/paste.ts
git commit -m "feat(web): paste-as-keystrokes module with ASCII-to-HID mapping"
```

---

### Task 5: Toolbar and VideoFeed components

**Files:**
- Create: `software/kvmd/web/src/components/Toolbar.astro`
- Create: `software/kvmd/web/src/components/VideoFeed.astro`
- Create: `software/kvmd/web/src/components/AtxControls.astro`
- Modify: `software/kvmd/web/src/pages/index.astro`

- [ ] **Step 1: Create AtxControls.astro**

```astro
---
// AtxControls.astro — Power/ForceOff/Reset buttons + LED indicators
---
<div class="flex items-center gap-3">
  <div class="flex items-center gap-2">
    <span id="power-led" class="inline-block w-2 h-2 bg-neutral"></span>
    <span class="text-[0.55rem] uppercase tracking-[0.12em] opacity-50 hidden sm:inline">PWR</span>
  </div>
  <div class="flex items-center gap-2">
    <span id="hdd-led" class="inline-block w-2 h-2 bg-neutral"></span>
    <span class="text-[0.55rem] uppercase tracking-[0.12em] opacity-50 hidden sm:inline">HDD</span>
  </div>
  <div class="w-px h-4 bg-base-300"></div>
  <button id="btn-power" class="btn btn-primary btn-xs uppercase tracking-[0.1em] text-[0.6rem] font-bold min-h-0 h-6">
    <span class="hidden sm:inline">Power</span><span class="sm:hidden">PWR</span>
  </button>
  <button id="btn-force-off" class="btn btn-error btn-xs uppercase tracking-[0.1em] text-[0.6rem] font-bold min-h-0 h-6">
    <span class="hidden sm:inline">Force Off</span><span class="sm:hidden">OFF</span>
  </button>
  <button id="btn-reset" class="btn btn-warning btn-xs uppercase tracking-[0.1em] text-[0.6rem] font-bold min-h-0 h-6">
    <span class="hidden sm:inline">Reset</span><span class="sm:hidden">RST</span>
  </button>
</div>

<script>
  import { setLedCallback, startPolling, powerPress, forceOff, resetPress } from '../scripts/atx';

  const powerLed = document.getElementById('power-led')!;
  const hddLed = document.getElementById('hdd-led')!;

  setLedCallback((power, hdd) => {
    powerLed.className = `inline-block w-2 h-2 ${power ? 'bg-success shadow-[0_0_6px_oklch(var(--color-success))]' : 'bg-neutral'}`;
    hddLed.className = `inline-block w-2 h-2 ${hdd ? 'bg-warning shadow-[0_0_6px_oklch(var(--color-warning))]' : 'bg-neutral'}`;
  });

  startPolling();

  document.getElementById('btn-power')!.addEventListener('click', powerPress);
  document.getElementById('btn-force-off')!.addEventListener('click', forceOff);
  document.getElementById('btn-reset')!.addEventListener('click', resetPress);
</script>
```

- [ ] **Step 2: Create Toolbar.astro**

```astro
---
// Toolbar.astro — single top bar with all controls
import AtxControls from './AtxControls.astro';
---
<header id="toolbar" class="h-9 min-h-9 bg-base-200 border-b border-base-300 flex items-center px-3 gap-3 flex-shrink-0 z-50">
  <!-- Brand -->
  <span class="text-xs font-bold uppercase tracking-[0.12em]">KVM</span>
  <div class="w-px h-4 bg-base-300"></div>

  <!-- ATX -->
  <AtxControls />
  <div class="w-px h-4 bg-base-300"></div>

  <!-- Tools -->
  <div class="flex items-center gap-2">
    <button id="btn-paste" class="btn btn-ghost btn-xs uppercase tracking-[0.1em] text-[0.6rem] font-semibold min-h-0 h-6 opacity-60 hover:opacity-100">
      Paste
    </button>
    <button id="btn-screenshot" class="btn btn-ghost btn-xs uppercase tracking-[0.1em] text-[0.6rem] font-semibold min-h-0 h-6 opacity-60 hover:opacity-100">
      Screenshot
    </button>
  </div>

  <!-- Spacer -->
  <div class="flex-1"></div>

  <!-- Capture status -->
  <span id="capture-status" class="text-[0.55rem] uppercase tracking-[0.1em] opacity-40 hidden md:inline">
    Click to capture
  </span>

  <div class="w-px h-4 bg-base-300"></div>

  <!-- Fullscreen -->
  <button id="btn-fullscreen" class="btn btn-ghost btn-xs min-h-0 h-6 px-1 opacity-60 hover:opacity-100" title="Fullscreen">
    <svg xmlns="http://www.w3.org/2000/svg" width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
      <path d="M8 3H5a2 2 0 0 0-2 2v3m18 0V5a2 2 0 0 0-2-2h-3m0 18h3a2 2 0 0 0 2-2v-3M3 16v3a2 2 0 0 0 2 2h3"/>
    </svg>
  </button>

  <!-- Theme -->
  <button id="btn-theme" class="btn btn-ghost btn-xs min-h-0 h-6 px-1 opacity-60 hover:opacity-100" title="Theme">
    <svg xmlns="http://www.w3.org/2000/svg" width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
      <circle cx="12" cy="12" r="10"/><path d="M12 2a7 7 0 0 0 0 20 4 4 0 0 1 0-8 4 4 0 0 0 0-8"/><circle cx="12" cy="9" r="1"/><circle cx="8" cy="13" r="1"/><circle cx="16" cy="13" r="1"/>
    </svg>
  </button>

  <div class="w-px h-4 bg-base-300"></div>

  <!-- Connection status -->
  <div id="ws-status" class="flex items-center gap-1.5">
    <span id="ws-dot" class="inline-block w-1.5 h-1.5 bg-error"></span>
    <span id="ws-label" class="text-[0.55rem] uppercase tracking-[0.1em] font-bold text-error">Disconnected</span>
  </div>
</header>
```

- [ ] **Step 3: Create VideoFeed.astro**

```astro
---
// VideoFeed.astro — MJPEG stream + capture overlay
---
<div id="video-container" class="flex-1 bg-base-100 relative cursor-pointer outline-none overflow-hidden" tabindex="0">
  <img
    id="video-stream"
    src="/api/video/stream"
    alt="KVM Video"
    class="w-full h-full object-contain block"
  />
  <div id="video-placeholder" class="absolute inset-0 flex items-center justify-center">
    <span class="text-[0.7rem] uppercase tracking-[0.15em] opacity-30">No video — connect HDMI</span>
  </div>
  <div id="video-overlay" class="absolute inset-0 flex items-end justify-center pb-4 pointer-events-none transition-opacity duration-300">
    <span class="text-[0.6rem] uppercase tracking-[0.08em] opacity-30">Click to capture keyboard &amp; mouse</span>
  </div>
</div>

<script>
  import { wsConnect, setStatusCallback, initCapture, isCaptured } from '../scripts/kvm';

  const videoBox = document.getElementById('video-container')!;
  const videoImg = document.getElementById('video-stream') as HTMLImageElement;
  const videoPlaceholder = document.getElementById('video-placeholder')!;
  const videoOverlay = document.getElementById('video-overlay')!;
  const wsDot = document.getElementById('ws-dot')!;
  const wsLabel = document.getElementById('ws-label')!;
  const captureStatus = document.getElementById('capture-status')!;

  // WebSocket status
  setStatusCallback((connected) => {
    wsDot.className = `inline-block w-1.5 h-1.5 ${connected ? 'bg-success shadow-[0_0_4px_oklch(var(--color-success))]' : 'bg-error animate-pulse'}`;
    wsLabel.className = `text-[0.55rem] uppercase tracking-[0.1em] font-bold ${connected ? 'text-success' : 'text-error'}`;
    wsLabel.textContent = connected ? 'Connected' : 'Disconnected';
  });

  // Capture
  initCapture(videoBox);

  // Update capture status text and video border
  const observer = new MutationObserver(() => {
    const cap = isCaptured();
    captureStatus.textContent = cap ? 'Captured — Esc to release' : 'Click to capture';
    captureStatus.style.opacity = cap ? '1' : '';
    captureStatus.style.color = cap ? 'oklch(var(--color-primary))' : '';
    videoBox.style.boxShadow = cap ? '0 0 0 2px oklch(var(--color-primary))' : '';
    videoOverlay.style.opacity = cap ? '0' : '';
  });
  observer.observe(videoBox, { attributes: true, attributeFilter: ['class'] });

  // Video stream check
  function checkVideo() {
    fetch('/api/video/snapshot').then(r => {
      if (r.ok) {
        videoImg.style.display = 'block';
        videoPlaceholder.style.display = 'none';
        if (!videoImg.src.includes('/api/video/stream')) {
          videoImg.src = '/api/video/stream?' + Date.now();
        }
      }
    }).catch(() => {});
  }

  // Fullscreen
  document.getElementById('btn-fullscreen')!.addEventListener('click', () => {
    if (!document.fullscreenElement) {
      document.documentElement.requestFullscreen().catch(console.error);
    } else {
      document.exitFullscreen();
    }
  });

  // Fullscreen toolbar auto-hide
  let hideTimer: ReturnType<typeof setTimeout> | null = null;
  const toolbar = document.getElementById('toolbar')!;

  document.addEventListener('fullscreenchange', () => {
    if (!document.fullscreenElement) {
      toolbar.style.transform = '';
      toolbar.style.position = '';
      if (hideTimer) clearTimeout(hideTimer);
    }
  });

  document.addEventListener('mousemove', (e) => {
    if (!document.fullscreenElement) return;
    if (e.clientY < 40) {
      toolbar.style.transform = 'translateY(0)';
      toolbar.style.position = 'fixed';
      toolbar.style.top = '0';
      toolbar.style.left = '0';
      toolbar.style.right = '0';
      toolbar.style.zIndex = '9999';
    }
    if (hideTimer) clearTimeout(hideTimer);
    hideTimer = setTimeout(() => {
      if (document.fullscreenElement) {
        toolbar.style.transform = 'translateY(-100%)';
      }
    }, 2000);
  });

  // Screenshot
  document.getElementById('btn-screenshot')!.addEventListener('click', async () => {
    try {
      const r = await fetch('/api/video/snapshot');
      if (!r.ok) return;
      const blob = await r.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `kvm-screenshot-${Date.now()}.jpg`;
      a.click();
      URL.revokeObjectURL(url);
    } catch (_) {}
  });

  // Init
  wsConnect();
  checkVideo();
  setInterval(checkVideo, 5000);
</script>
```

- [ ] **Step 4: Update index.astro to use components**

```astro
---
import Layout from '../layouts/Layout.astro';
import Toolbar from '../components/Toolbar.astro';
import VideoFeed from '../components/VideoFeed.astro';
---
<Layout>
  <Toolbar />
  <VideoFeed />
</Layout>
```

- [ ] **Step 5: Start backend and frontend, verify in browser**

Run in terminal 1: `mise run kvmd:vm`
Run in terminal 2: `cd software/kvmd/web && npm run dev`

Open http://localhost:4321 — verify:
- Toolbar renders with KVM label, ATX buttons, status indicator
- Video stream appears (proxied from :8080)
- Click video → pointer lock engages, capture status updates
- Esc → releases capture
- ATX buttons trigger POST requests (check server logs)
- Connection status shows "Connected" with green dot
- Fullscreen button works

- [ ] **Step 6: Commit**

```bash
git add software/kvmd/web/src/components/ software/kvmd/web/src/pages/index.astro
git commit -m "feat(web): toolbar, video feed, and ATX controls components"
```

---

### Task 6: Paste modal component

**Files:**
- Create: `software/kvmd/web/src/components/PasteModal.astro`
- Modify: `software/kvmd/web/src/pages/index.astro`

- [ ] **Step 1: Create PasteModal.astro**

```astro
---
// PasteModal.astro — paste text as HID keystrokes
---
<dialog id="paste-modal" class="modal">
  <div class="modal-box bg-base-200 border border-base-300 max-w-md">
    <h3 class="text-xs font-bold uppercase tracking-[0.15em] mb-3">Paste as Keystrokes</h3>
    <textarea
      id="paste-text"
      class="textarea textarea-bordered w-full h-32 bg-base-100 border-base-300 text-sm font-mono resize-none focus:border-primary focus:outline-none"
      placeholder="Paste text here..."
    ></textarea>
    <div class="flex items-center gap-3 mt-3">
      <label class="text-[0.6rem] uppercase tracking-[0.1em] opacity-50">Delay (ms)</label>
      <input
        id="paste-delay"
        type="number"
        value="50"
        min="10"
        max="500"
        class="input input-bordered input-xs w-20 bg-base-100 border-base-300 text-sm focus:border-primary focus:outline-none"
      />
      <div class="flex-1"></div>
      <button id="paste-cancel" class="btn btn-ghost btn-sm uppercase tracking-[0.1em] text-[0.6rem] font-bold">Cancel</button>
      <button id="paste-send" class="btn btn-primary btn-sm uppercase tracking-[0.1em] text-[0.6rem] font-bold">Send</button>
    </div>
    <div id="paste-progress" class="hidden mt-2">
      <div class="text-[0.55rem] uppercase tracking-[0.1em] opacity-50">Typing...</div>
    </div>
  </div>
  <form method="dialog" class="modal-backdrop">
    <button>close</button>
  </form>
</dialog>

<script>
  import { pasteText, cancelPaste, isPasting } from '../scripts/paste';

  const modal = document.getElementById('paste-modal') as HTMLDialogElement;
  const textArea = document.getElementById('paste-text') as HTMLTextAreaElement;
  const delayInput = document.getElementById('paste-delay') as HTMLInputElement;
  const sendBtn = document.getElementById('paste-send')!;
  const cancelBtn = document.getElementById('paste-cancel')!;
  const progress = document.getElementById('paste-progress')!;

  document.getElementById('btn-paste')!.addEventListener('click', () => {
    textArea.value = '';
    progress.classList.add('hidden');
    modal.showModal();
    textArea.focus();
  });

  sendBtn.addEventListener('click', async () => {
    const text = textArea.value;
    if (!text) return;
    const delay = parseInt(delayInput.value) || 50;

    sendBtn.classList.add('hidden');
    progress.classList.remove('hidden');

    await pasteText(text, delay);

    sendBtn.classList.remove('hidden');
    progress.classList.add('hidden');
    modal.close();
  });

  cancelBtn.addEventListener('click', () => {
    if (isPasting()) {
      cancelPaste();
    }
    modal.close();
  });
</script>
```

- [ ] **Step 2: Add PasteModal to index.astro**

Update `software/kvmd/web/src/pages/index.astro`:

```astro
---
import Layout from '../layouts/Layout.astro';
import Toolbar from '../components/Toolbar.astro';
import VideoFeed from '../components/VideoFeed.astro';
import PasteModal from '../components/PasteModal.astro';
---
<Layout>
  <Toolbar />
  <VideoFeed />
  <PasteModal />
</Layout>
```

- [ ] **Step 3: Test paste functionality**

With backend running (`mise run kvmd:vm`), open http://localhost:4321:
- Click "Paste" in toolbar → modal opens
- Type "hello" in textarea, click Send
- Verify HID key events appear in backend logs
- Click Cancel mid-paste → verify it stops

- [ ] **Step 4: Commit**

```bash
git add software/kvmd/web/src/components/PasteModal.astro software/kvmd/web/src/pages/index.astro
git commit -m "feat(web): paste-as-keystrokes modal"
```

---

### Task 7: Theme switcher component

**Files:**
- Create: `software/kvmd/web/src/components/ThemeSelect.astro`
- Modify: `software/kvmd/web/src/pages/index.astro`

- [ ] **Step 1: Create ThemeSelect.astro**

Adapted from omfreebdy's ThemeSelect. The theme card markup and styles come from `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site/src/components/overrides/ThemeSelect.astro`. Simplified for KVM (no Starlight duplicate handling).

```astro
---
import themesData from '../data/themes.json';

interface Theme {
  name: string;
  label: string;
  dark: boolean;
  colors: {
    background: string;
    foreground: string;
    accent: string;
    red: string;
    green: string;
    blue: string;
    magenta: string;
    cyan: string;
    yellow: string;
  };
}

const themes = themesData as Theme[];
const darkThemes = themes.filter(t => t.dark);
const lightThemes = themes.filter(t => !t.dark);
---

<dialog id="theme-modal" class="modal">
  <div class="modal-box bg-base-100 border border-base-300 max-w-3xl p-6">
    <div class="flex items-center justify-between mb-4">
      <h3 class="text-xs font-bold uppercase tracking-[0.15em]">Choose Theme</h3>
      <form method="dialog">
        <button class="btn btn-ghost btn-sm btn-square min-h-0 h-6 w-6">
          <svg xmlns="http://www.w3.org/2000/svg" width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M18 6 6 18"/><path d="m6 6 12 12"/></svg>
        </button>
      </form>
    </div>

    <div class="space-y-5">
      <div>
        <div class="text-[0.6rem] font-semibold opacity-40 uppercase tracking-[0.12em] mb-2">Dark ({darkThemes.length})</div>
        <div class="grid grid-cols-2 sm:grid-cols-3 gap-3">
          {darkThemes.map((theme) => (
            <button
              class="theme-card"
              data-theme-name={theme.name}
              data-theme-label={theme.label}
              style={`--tc-bg: ${theme.colors.background}; --tc-fg: ${theme.colors.foreground}; --tc-accent: ${theme.colors.accent}; --tc-red: ${theme.colors.red}; --tc-green: ${theme.colors.green}; --tc-yellow: ${theme.colors.yellow}; --tc-blue: ${theme.colors.blue}; --tc-magenta: ${theme.colors.magenta}; --tc-cyan: ${theme.colors.cyan}`}
            >
              <div class="tc-preview" style={`background: ${theme.colors.background}; color: ${theme.colors.foreground}`}>
                <div class="tc-code" style="font-size:7px;line-height:1.4">
                  <div><span style={`color:${theme.colors.green}`}>$</span> kvm <span style={`color:${theme.colors.accent}`}>{theme.name}</span></div>
                </div>
              </div>
              <div class="tc-swatch">
                <i style={`background:${theme.colors.red}`}></i>
                <i style={`background:${theme.colors.green}`}></i>
                <i style={`background:${theme.colors.yellow}`}></i>
                <i style={`background:${theme.colors.blue}`}></i>
                <i style={`background:${theme.colors.magenta}`}></i>
                <i style={`background:${theme.colors.cyan}`}></i>
              </div>
              <div class="tc-label" style={`background:${theme.colors.background};color:${theme.colors.foreground}`}>{theme.label}</div>
            </button>
          ))}
        </div>
      </div>

      <div>
        <div class="text-[0.6rem] font-semibold opacity-40 uppercase tracking-[0.12em] mb-2">Light ({lightThemes.length})</div>
        <div class="grid grid-cols-2 sm:grid-cols-3 gap-3">
          {lightThemes.map((theme) => (
            <button
              class="theme-card"
              data-theme-name={theme.name}
              data-theme-label={theme.label}
              style={`--tc-bg: ${theme.colors.background}; --tc-fg: ${theme.colors.foreground}; --tc-accent: ${theme.colors.accent}; --tc-red: ${theme.colors.red}; --tc-green: ${theme.colors.green}; --tc-yellow: ${theme.colors.yellow}; --tc-blue: ${theme.colors.blue}; --tc-magenta: ${theme.colors.magenta}; --tc-cyan: ${theme.colors.cyan}`}
            >
              <div class="tc-preview" style={`background: ${theme.colors.background}; color: ${theme.colors.foreground}`}>
                <div class="tc-code" style="font-size:7px;line-height:1.4">
                  <div><span style={`color:${theme.colors.green}`}>$</span> kvm <span style={`color:${theme.colors.accent}`}>{theme.name}</span></div>
                </div>
              </div>
              <div class="tc-swatch">
                <i style={`background:${theme.colors.red}`}></i>
                <i style={`background:${theme.colors.green}`}></i>
                <i style={`background:${theme.colors.yellow}`}></i>
                <i style={`background:${theme.colors.blue}`}></i>
                <i style={`background:${theme.colors.magenta}`}></i>
                <i style={`background:${theme.colors.cyan}`}></i>
              </div>
              <div class="tc-label" style={`background:${theme.colors.background};color:${theme.colors.foreground}`}>{theme.label}</div>
            </button>
          ))}
        </div>
      </div>
    </div>
  </div>
  <form method="dialog" class="modal-backdrop"><button>close</button></form>
</dialog>

<script>
  const storageKey = 'kvm-theme';
  const modal = document.getElementById('theme-modal') as HTMLDialogElement;

  document.getElementById('btn-theme')!.addEventListener('click', () => {
    updateActive();
    modal.showModal();
  });

  function updateActive() {
    const current = localStorage.getItem(storageKey) || 'catppuccin';
    document.querySelectorAll('.theme-card').forEach(card => {
      const name = (card as HTMLElement).dataset.themeName;
      card.classList.toggle('tc-active', name === current);
    });
  }

  document.querySelectorAll('.theme-card').forEach(card => {
    card.addEventListener('click', () => {
      const el = card as HTMLElement;
      const theme = el.dataset.themeName!;
      document.documentElement.setAttribute('data-theme', theme);
      localStorage.setItem(storageKey, theme);
      updateActive();
      modal.close();
    });
  });
</script>

<style is:global>
  .theme-card {
    display: block;
    width: 100%;
    font: inherit;
    padding: 0;
    text-align: left;
    cursor: pointer;
    overflow: hidden;
    border: 1px solid var(--color-base-300);
    transition: border-color 0.15s ease;
  }
  .theme-card:hover { border-color: var(--color-primary); }
  .theme-card.tc-active {
    border-color: var(--color-primary);
    box-shadow: 0 0 0 2px var(--color-primary);
  }
  .tc-preview { padding: 0.375rem 0.5rem; }
  .tc-swatch { display: flex; height: 2px; line-height: 0; font-size: 0; }
  .tc-swatch i { flex: 1; display: block; }
  .tc-label {
    padding: 0.25rem 0.5rem;
    font-weight: 600;
    font-size: 0.6875rem;
    border-top: 1px solid color-mix(in srgb, var(--tc-fg) 10%, transparent);
  }
</style>
```

- [ ] **Step 2: Add ThemeSelect to index.astro**

```astro
---
import Layout from '../layouts/Layout.astro';
import Toolbar from '../components/Toolbar.astro';
import VideoFeed from '../components/VideoFeed.astro';
import PasteModal from '../components/PasteModal.astro';
import ThemeSelect from '../components/ThemeSelect.astro';
---
<Layout>
  <Toolbar />
  <VideoFeed />
  <PasteModal />
  <ThemeSelect />
</Layout>
```

- [ ] **Step 3: Test theme switching**

Open http://localhost:4321:
- Click theme icon in toolbar → modal opens with 17 themes
- Click "Gruvbox" → page instantly recolors
- Reload page → theme persists (localStorage)
- Click "Flexoki Light" → verify light theme works
- Return to "Catppuccin" → verify default

- [ ] **Step 4: Commit**

```bash
git add software/kvmd/web/src/components/ThemeSelect.astro software/kvmd/web/src/pages/index.astro
git commit -m "feat(web): theme switcher with 17 omfreebdy themes"
```

---

### Task 8: Update Python server for Astro dist output

**Files:**
- Modify: `software/kvmd/kvmd/server.py:9,63-64,102-110`
- Modify: `software/kvmd/tests/test_server.py`

- [ ] **Step 1: Update server.py to serve from dist/ with fallback**

Replace lines 9, 63-64, and 102-110 in `software/kvmd/kvmd/server.py`:

```python
# Line 9: Change WEB_DIR to check for dist/ first
DIST_DIR = Path(__file__).parent.parent / "web" / "dist"
LEGACY_WEB_DIR = Path(__file__).parent.parent / "web"

# Lines 63-64: Update _index to serve from correct dir
async def _index(request):
    web_dir = request.app["web_dir"]
    return web.FileResponse(web_dir / "index.html")

# Lines 102-110: Update create_app to detect dist/ vs legacy
def create_app(hid, atx, video=None) -> web.Application:
    """Create and return the aiohttp Application with all routes configured."""
    app = web.Application()
    app["hid"] = hid
    app["atx"] = atx
    if video:
        app["video"] = video

    # Serve from Astro dist/ if built, otherwise fall back to legacy web/
    if DIST_DIR.exists() and (DIST_DIR / "index.html").exists():
        web_dir = DIST_DIR
    else:
        web_dir = LEGACY_WEB_DIR
    app["web_dir"] = web_dir

    app.router.add_get("/ws", _ws_handler)
    app.router.add_get("/api/atx", _atx_state)
    app.router.add_post("/api/atx/power", _atx_power)
    app.router.add_post("/api/atx/power-long", _atx_power_long)
    app.router.add_post("/api/atx/reset", _atx_reset)
    app.router.add_get("/api/video/stream", _video_stream)
    app.router.add_get("/api/video/snapshot", _video_snapshot)
    app.router.add_get("/", _index)
    # Catch-all static — must be last. Serves _astro/ (dist) or static/ (legacy)
    app.router.add_static("/", web_dir)
    return app
```

- [ ] **Step 2: Run existing server tests to verify no regressions**

Run: `cd software/kvmd && python -m pytest tests/ -v`
Expected: All 19 tests pass. The tests use `create_app()` which will fall back to `LEGACY_WEB_DIR` since `dist/` doesn't exist in test env.

- [ ] **Step 3: Build the frontend and verify production serving**

```bash
cd software/kvmd/web && npm run build
```

Then start the backend: `mise run kvmd:vm`
Open http://localhost:8080 — verify the Astro-built UI loads correctly from `dist/`.

- [ ] **Step 4: Commit**

```bash
git add software/kvmd/kvmd/server.py
git commit -m "feat(server): serve Astro dist/ with legacy fallback"
```

---

### Task 9: Add mise kvmd:dev task

**Files:**
- Modify: `mise.toml` (add new task after the existing kvmd tasks)

- [ ] **Step 1: Add kvmd:dev task to mise.toml**

Add after the existing `kvmd:vm` task block:

```toml
[tasks."kvmd:dev"]
description = "Run kvmd backend + Astro dev server for frontend development"
run = """
#!/usr/bin/env bash
set -euo pipefail

ROOT="{{config_root}}"
KVMD_DIR="$ROOT/software/kvmd"
WEB_DIR="$KVMD_DIR/web"
VM_DIR="$ROOT/.tools/vm"
QMP_SOCK="$VM_DIR/qmp.sock"
ISO="$VM_DIR/alpine.iso"

export PYTHONPATH="$ROOT/software/sim:$KVMD_DIR:${PYTHONPATH:-}"

mkdir -p "$VM_DIR"

# Download Alpine ISO if needed
if [ ! -f "$ISO" ]; then
  echo "Downloading Alpine Linux ISO..."
  curl -L -o "$ISO" "https://dl-cdn.alpinelinux.org/alpine/v3.21/releases/x86_64/alpine-virt-3.21.3-x86_64.iso"
fi

# Start QEMU VM
qemu-system-x86_64 \
  -m 256 -smp 1 \
  -cdrom "$ISO" \
  -boot d \
  -display none \
  -vnc :0 \
  -qmp unix:"$QMP_SOCK",server,nowait \
  -daemonize \
  -pidfile "$VM_DIR/qemu.pid"

sleep 2

SIM_DIR="$ROOT/software/sim"
socat -d -d pty,raw,echo=0,link="$SIM_DIR/uart-kvmd" pty,raw,echo=0,link="$SIM_DIR/uart-esp32" &
SOCAT_PID=$!
sleep 1

uv run "$SIM_DIR/hid_qemu_bridge.py" \
  --uart "$SIM_DIR/uart-esp32" \
  --qmp "$QMP_SOCK" &
BRIDGE_PID=$!

uv run "$KVMD_DIR/run_vm.py" \
  --uart "$SIM_DIR/uart-kvmd" \
  --vnc-host 127.0.0.1 \
  --vnc-port 5900 \
  --port 8080 &
KVMD_PID=$!

# Start Astro dev server
cd "$WEB_DIR" && npm run dev &
ASTRO_PID=$!

echo ""
echo "Backend: http://localhost:8080"
echo "Frontend dev: http://localhost:4321 (use this for development)"
echo "Press Ctrl+C to stop all."

cleanup() {
  kill $SOCAT_PID $BRIDGE_PID $KVMD_PID $ASTRO_PID 2>/dev/null
  QEMU_PID=$(cat "$VM_DIR/qemu.pid" 2>/dev/null)
  [ -n "$QEMU_PID" ] && kill "$QEMU_PID" 2>/dev/null
  rm -f "$QMP_SOCK" "$VM_DIR/qemu.pid" "$SIM_DIR/uart-kvmd" "$SIM_DIR/uart-esp32"
}
trap cleanup INT TERM
wait
"""
```

- [ ] **Step 2: Test the dev task**

Run: `mise run kvmd:dev`
Expected: Backend starts on :8080, Astro dev server starts on :4321 with HMR working.

- [ ] **Step 3: Commit**

```bash
git add mise.toml
git commit -m "feat: add mise kvmd:dev task for frontend development"
```

---

### Task 10: Clean up old static files

**Files:**
- Delete: `software/kvmd/web/index.html`
- Delete: `software/kvmd/web/static/kvm.css`
- Delete: `software/kvmd/web/static/kvm.js`

- [ ] **Step 1: Build Astro frontend to ensure dist/ exists**

Run: `cd software/kvmd/web && npm run build`

- [ ] **Step 2: Verify production serving works from dist/**

Run: `mise run kvmd:vm`
Open http://localhost:8080 — verify the Astro-built UI loads.

- [ ] **Step 3: Remove old static files**

```bash
rm software/kvmd/web/index.html
rm -rf software/kvmd/web/static/
```

- [ ] **Step 4: Run server tests to verify nothing broke**

Run: `cd software/kvmd && python -m pytest tests/ -v`
Expected: All tests pass (they don't depend on the static files).

- [ ] **Step 5: Commit**

```bash
git rm software/kvmd/web/index.html software/kvmd/web/static/kvm.css software/kvmd/web/static/kvm.js
git commit -m "chore: remove legacy static frontend files"
```

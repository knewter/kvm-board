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
  44:0x46,145:0x47,42:0x48, // PrintScreen, ScrollLock, Pause
  45:0x49,36:0x4A,33:0x4B,46:0x4C,35:0x4D,34:0x4E,
  39:0x4F,37:0x50,40:0x51,38:0x52,
  // Modifier keys — must be in KEY_MAP so releases get sent
  16:0xE1, // Left Shift
  17:0xE0, // Left Control
  18:0xE2, // Left Alt
  91:0xE3, // Left Meta (Super/Win)
};

export function modBits(e: KeyboardEvent): number {
  let m = 0;
  if (e.ctrlKey) m |= 0x01;
  if (e.shiftKey) m |= 0x02;
  if (e.altKey) m |= 0x04;
  if (e.metaKey) m |= 0x08;
  return m;
}

let MOUSE_SENSITIVITY = 0.75;

export function setMouseSensitivity(val: number) {
  MOUSE_SENSITIVITY = val;
  localStorage.setItem('kvm-mouse-sensitivity', String(val));
}

export function getMouseSensitivity(): number {
  return MOUSE_SENSITIVITY;
}

// Restore from localStorage
const saved = localStorage.getItem('kvm-mouse-sensitivity');
if (saved) MOUSE_SENSITIVITY = parseFloat(saved) || 0.75;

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

// Send a key combo to the target (e.g. Ctrl+Alt+Del)
// keycodes: array of HID keycodes to press simultaneously
// modifier: combined modifier byte
export async function sendKeyCombo(modifier: number, keycodes: number[]) {
  // Press all keys
  for (const kc of keycodes) {
    wsSend({ type: 'key', keycode: kc, modifier, state: true });
    await new Promise(r => setTimeout(r, 20));
  }
  // Release all keys
  for (const kc of keycodes.reverse()) {
    wsSend({ type: 'key', keycode: kc, modifier: 0, state: false });
    await new Promise(r => setTimeout(r, 20));
  }
}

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

  // Keyboard — double-Escape to release capture, single Escape sent to target
  let lastEscTime = 0;
  document.addEventListener('keydown', (e) => {
    if (!captured) return;
    if (e.key === 'Escape') {
      const now = Date.now();
      if (now - lastEscTime < 400) {
        // Double-tap Escape → release capture
        lastEscTime = 0;
        stopCapture(videoEl);
        return;
      }
      lastEscTime = now;
      // Send single Escape to target
    }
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

"use strict";

// ---- WebSocket with auto-reconnect ----

let ws = null;
let pointerLocked = false;
let keyboardActive = false;

const statusEl = document.getElementById("ws-status");
const captureArea = document.getElementById("capture-area");
const videoContainer = document.getElementById("video-container");
const powerLedDot = document.getElementById("power-led-dot");
const hddLedDot = document.getElementById("hdd-led-dot");

function wsConnect() {
  // Use location.host but fix 0.0.0.0 → localhost (0.0.0.0 isn't a valid WS target)
  const host = location.hostname === "0.0.0.0" ? "localhost" : location.hostname;
  ws = new WebSocket(`ws://${host}:${location.port}/ws`);

  ws.onopen = () => {
    statusEl.textContent = "Connected";
    statusEl.className = "status connected";
  };

  ws.onclose = () => {
    statusEl.textContent = "Disconnected";
    statusEl.className = "status disconnected";
    setTimeout(wsConnect, 2000);
  };

  ws.onerror = () => {
    ws.close();
  };
}

function wsSend(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  }
}

// ---- Browser keyCode → USB HID keycode mapping ----

const KEY_MAP = {
  65: 0x04, 66: 0x05, 67: 0x06, 68: 0x07, 69: 0x08, // a-e
  70: 0x09, 71: 0x0A, 72: 0x0B, 73: 0x0C, 74: 0x0D, // f-j
  75: 0x0E, 76: 0x0F, 77: 0x10, 78: 0x11, 79: 0x12, // k-o
  80: 0x13, 81: 0x14, 82: 0x15, 83: 0x16, 84: 0x17, // p-t
  85: 0x18, 86: 0x19, 87: 0x1A, 88: 0x1B, 89: 0x1C, // u-y
  90: 0x1D,                                            // z
  49: 0x1E, 50: 0x1F, 51: 0x20, 52: 0x21, 53: 0x22, // 1-5
  54: 0x23, 55: 0x24, 56: 0x25, 57: 0x26, 48: 0x27, // 6-0
  13: 0x28,  // Enter
  27: 0x29,  // Escape
  8:  0x2A,  // Backspace
  9:  0x2B,  // Tab
  32: 0x2C,  // Space
  189: 0x2D, 187: 0x2E,                               // - =
  219: 0x2F, 221: 0x30, 220: 0x31,                    // [ ] backslash
  186: 0x33, 222: 0x34, 192: 0x35,                    // ; ' `
  188: 0x36, 190: 0x37, 191: 0x38,                    // , . /
  20: 0x39,  // CapsLock
  112: 0x3A, 113: 0x3B, 114: 0x3C, 115: 0x3D,        // F1-F4
  116: 0x3E, 117: 0x3F, 118: 0x40, 119: 0x41,        // F5-F8
  120: 0x42, 121: 0x43, 122: 0x44, 123: 0x45,        // F9-F12
  45: 0x49, 36: 0x4A, 33: 0x4B,                       // Insert Home PageUp
  46: 0x4C, 35: 0x4D, 34: 0x4E,                       // Delete End PageDown
  39: 0x4F, 37: 0x50, 40: 0x51, 38: 0x52,            // Right Left Down Up
};

function hidKeycode(browserKeyCode) {
  return KEY_MAP[browserKeyCode] || 0;
}

// ---- Keyboard capture ----
// Active when: pointer is locked OR video/capture area was clicked

function activateKeyboard() {
  keyboardActive = true;
  captureArea.textContent = "Keyboard active — click elsewhere to deactivate";
  captureArea.classList.add("locked");
}

function deactivateKeyboard() {
  if (pointerLocked) return; // Don't deactivate while pointer is locked
  keyboardActive = false;
  captureArea.textContent = "Click here to capture mouse";
  captureArea.classList.remove("locked");
}

// Click on video or capture area activates keyboard
if (videoContainer) {
  videoContainer.addEventListener("click", activateKeyboard);
}
captureArea.addEventListener("click", () => {
  activateKeyboard();
  captureArea.requestPointerLock();
});

// Click outside deactivates (but not on our controls)
document.addEventListener("click", (e) => {
  if (e.target.closest(".video-section, .capture-section")) return;
  if (e.target.closest("button, a")) {
    deactivateKeyboard();
  }
});

document.addEventListener("keydown", (e) => {
  if (!keyboardActive && !pointerLocked) return;
  // Don't capture Escape when not pointer-locked (let it deactivate keyboard)
  if (e.key === "Escape" && !pointerLocked) {
    deactivateKeyboard();
    return;
  }
  e.preventDefault();
  const hid = hidKeycode(e.keyCode);
  if (hid) {
    wsSend({ type: "key", keycode: hid, modifier: modifierBits(e), state: true });
  }
});

document.addEventListener("keyup", (e) => {
  if (!keyboardActive && !pointerLocked) return;
  e.preventDefault();
  const hid = hidKeycode(e.keyCode);
  if (hid) {
    wsSend({ type: "key", keycode: hid, modifier: modifierBits(e), state: false });
  }
});

function modifierBits(e) {
  let mod = 0;
  if (e.ctrlKey)  mod |= 0x01;
  if (e.shiftKey) mod |= 0x02;
  if (e.altKey)   mod |= 0x04;
  if (e.metaKey)  mod |= 0x08;
  return mod;
}

// ---- Mouse capture (pointer lock) ----

document.addEventListener("pointerlockchange", () => {
  pointerLocked = document.pointerLockElement === captureArea;
  if (pointerLocked) {
    activateKeyboard();
  }
  captureArea.classList.toggle("locked", pointerLocked);
});

const MOUSE_SENSITIVITY = 0.5; // Reduce mouse speed (1.0 = raw, 0.5 = half)

document.addEventListener("mousemove", (e) => {
  if (!pointerLocked) return;
  const dx = Math.round(e.movementX * MOUSE_SENSITIVITY);
  const dy = Math.round(e.movementY * MOUSE_SENSITIVITY);
  if (dx !== 0 || dy !== 0) {
    wsSend({ type: "mouse_move", dx, dy });
  }
});

document.addEventListener("mousedown", (e) => {
  if (!pointerLocked) return;
  e.preventDefault();
  wsSend({ type: "mouse_button", buttons: e.buttons });
});

document.addEventListener("mouseup", (e) => {
  if (!pointerLocked) return;
  e.preventDefault();
  wsSend({ type: "mouse_button", buttons: e.buttons });
});

// Block browser context menu when pointer is locked
document.addEventListener("contextmenu", (e) => {
  if (pointerLocked || keyboardActive) {
    e.preventDefault();
  }
});

document.addEventListener("wheel", (e) => {
  if (!pointerLocked) return;
  e.preventDefault();
  const delta = e.deltaY > 0 ? 1 : -1;
  wsSend({ type: "mouse_scroll", delta });
}, { passive: false });

// ---- ATX controls ----

function atxPower() {
  fetch("/api/atx/power", { method: "POST" }).catch(console.error);
}

function atxForceOff() {
  fetch("/api/atx/power-long", { method: "POST" }).catch(console.error);
}

function atxReset() {
  fetch("/api/atx/reset", { method: "POST" }).catch(console.error);
}

// ---- ATX LED polling ----

async function pollAtxState() {
  try {
    const resp = await fetch("/api/atx");
    if (resp.ok) {
      const data = await resp.json();
      setLed(powerLedDot, data.power_led);
      setLed(hddLedDot, data.hdd_led);
    }
  } catch (_) {
    // ignore — will retry next interval
  }
}

function setLed(el, on) {
  if (on) {
    el.classList.add("on");
  } else {
    el.classList.remove("on");
  }
}

setInterval(pollAtxState, 2000);

// ---- Video stream detection ----

function checkVideoStream() {
  const img = document.getElementById("video-stream");
  const ph = document.getElementById("video-placeholder");
  if (!img || !ph) return;

  fetch("/api/video/snapshot").then(resp => {
    if (resp.ok) {
      img.style.display = "block";
      ph.style.display = "none";
      img.src = "/api/video/stream?" + Date.now();
    }
  }).catch(() => {});
}

// ---- Fullscreen ----

function toggleFullscreen() {
  const section = document.getElementById("video-section");
  const toolbar = document.getElementById("fullscreen-toolbar");

  if (!document.fullscreenElement) {
    section.requestFullscreen().then(() => {
      toolbar.style.display = "flex";
      // Auto-capture mouse in fullscreen
      activateKeyboard();
      captureArea.requestPointerLock();
    }).catch(() => {});
  } else {
    document.exitFullscreen();
  }
}

document.addEventListener("fullscreenchange", () => {
  const toolbar = document.getElementById("fullscreen-toolbar");
  if (!document.fullscreenElement) {
    toolbar.style.display = "none";
  }
});

// ---- Init ----
wsConnect();
pollAtxState();
checkVideoStream();
setInterval(checkVideoStream, 5000);

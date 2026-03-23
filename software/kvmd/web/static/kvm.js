"use strict";

// ---- State ----
let ws = null;
let captured = false;
const MOUSE_SENSITIVITY = 0.5;

// ---- Elements ----
const videoBox = document.getElementById("video-container");
const videoImg = document.getElementById("video-stream");
const videoPlaceholder = document.getElementById("video-placeholder");
const videoOverlay = document.getElementById("video-overlay");
const captureStatus = document.getElementById("capture-status");
const statusEl = document.getElementById("ws-status");
const powerLedDot = document.getElementById("power-led-dot");
const hddLedDot = document.getElementById("hdd-led-dot");

// ---- WebSocket ----
function wsConnect() {
  const host = location.hostname === "0.0.0.0" ? "localhost" : location.hostname;
  ws = new WebSocket(`ws://${host}:${location.port}/ws`);
  ws.onopen = () => { statusEl.textContent = "Connected"; statusEl.className = "status connected"; };
  ws.onclose = () => { statusEl.textContent = "Disconnected"; statusEl.className = "status disconnected"; setTimeout(wsConnect, 2000); };
  ws.onerror = () => ws.close();
}

function wsSend(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

// ---- HID keycode map (browser keyCode → USB HID) ----
const KEY_MAP = {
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

function modBits(e) {
  let m = 0;
  if (e.ctrlKey) m |= 0x01; if (e.shiftKey) m |= 0x02;
  if (e.altKey) m |= 0x04; if (e.metaKey) m |= 0x08;
  return m;
}

// ---- Capture (click video to capture keyboard + mouse) ----
function startCapture() {
  captured = true;
  videoBox.classList.add("captured");
  captureStatus.textContent = "Captured — press Esc to release";
  captureStatus.classList.add("active");
  videoBox.requestPointerLock();
}

function stopCapture() {
  captured = false;
  videoBox.classList.remove("captured");
  captureStatus.innerHTML = '<kbd>Click video</kbd> to capture &mdash; <kbd>Esc</kbd> to release';
  captureStatus.classList.remove("active");
  if (document.pointerLockElement) document.exitPointerLock();
}

videoBox.addEventListener("click", startCapture);

document.addEventListener("pointerlockchange", () => {
  if (!document.pointerLockElement && captured) stopCapture();
});

// ---- Keyboard ----
document.addEventListener("keydown", (e) => {
  if (!captured) return;
  if (e.key === "Escape") { stopCapture(); return; }
  e.preventDefault();
  const hid = KEY_MAP[e.keyCode];
  if (hid) wsSend({ type: "key", keycode: hid, modifier: modBits(e), state: true });
});

document.addEventListener("keyup", (e) => {
  if (!captured) return;
  e.preventDefault();
  const hid = KEY_MAP[e.keyCode];
  if (hid) wsSend({ type: "key", keycode: hid, modifier: modBits(e), state: false });
});

// ---- Mouse ----
document.addEventListener("mousemove", (e) => {
  if (!captured) return;
  const dx = Math.round(e.movementX * MOUSE_SENSITIVITY);
  const dy = Math.round(e.movementY * MOUSE_SENSITIVITY);
  if (dx || dy) wsSend({ type: "mouse_move", dx, dy });
});

document.addEventListener("mousedown", (e) => {
  if (!captured) return;
  e.preventDefault();
  wsSend({ type: "mouse_button", buttons: e.buttons });
});

document.addEventListener("mouseup", (e) => {
  if (!captured) return;
  e.preventDefault();
  wsSend({ type: "mouse_button", buttons: e.buttons });
});

document.addEventListener("wheel", (e) => {
  if (!captured) return;
  e.preventDefault();
  wsSend({ type: "mouse_scroll", delta: e.deltaY > 0 ? 1 : -1 });
}, { passive: false });

document.addEventListener("contextmenu", (e) => { if (captured) e.preventDefault(); });

// ---- ATX ----
document.getElementById("btn-power").addEventListener("click", () => fetch("/api/atx/power", { method: "POST" }));
document.getElementById("btn-force-off").addEventListener("click", () => fetch("/api/atx/power-long", { method: "POST" }));
document.getElementById("btn-reset").addEventListener("click", () => fetch("/api/atx/reset", { method: "POST" }));

async function pollAtx() {
  try {
    const r = await fetch("/api/atx");
    if (r.ok) {
      const d = await r.json();
      powerLedDot.classList.toggle("on", d.power_led);
      hddLedDot.classList.toggle("on", d.hdd_led);
    }
  } catch (_) {}
}
setInterval(pollAtx, 2000);

// ---- Fullscreen ----
document.getElementById("btn-fullscreen").addEventListener("click", () => {
  const section = document.getElementById("video-section");
  if (!document.fullscreenElement) {
    section.requestFullscreen().then(() => startCapture()).catch(console.error);
  } else {
    document.exitFullscreen();
  }
});

document.addEventListener("fullscreenchange", () => {
  if (!document.fullscreenElement && captured) stopCapture();
});

// ---- Video stream ----
function checkVideo() {
  fetch("/api/video/snapshot").then(r => {
    if (r.ok) {
      videoImg.style.display = "block";
      videoPlaceholder.style.display = "none";
      if (!videoImg.src.includes("/api/video/stream")) {
        videoImg.src = "/api/video/stream?" + Date.now();
      }
    }
  }).catch(() => {});
}

// ---- Init ----
wsConnect();
pollAtx();
checkVideo();
setInterval(checkVideo, 5000);

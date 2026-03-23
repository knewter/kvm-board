"use strict";

// ---- WebSocket with auto-reconnect ----

let ws = null;
let pointerLocked = false;

const statusEl = document.getElementById("ws-status");
const captureArea = document.getElementById("capture-area");
const powerLedDot = document.getElementById("power-led-dot");
const hddLedDot = document.getElementById("hdd-led-dot");

function wsConnect() {
  ws = new WebSocket(`ws://${location.host}/ws`);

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

// ---- Keyboard capture (only when pointer is locked) ----

document.addEventListener("keydown", (e) => {
  if (!pointerLocked) return;
  e.preventDefault();
  wsSend({ type: "key", keycode: e.keyCode, modifier: modifierBits(e), state: true });
});

document.addEventListener("keyup", (e) => {
  if (!pointerLocked) return;
  e.preventDefault();
  wsSend({ type: "key", keycode: e.keyCode, modifier: modifierBits(e), state: false });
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

captureArea.addEventListener("click", () => {
  captureArea.requestPointerLock();
});

document.addEventListener("pointerlockchange", () => {
  pointerLocked = document.pointerLockElement === captureArea;
  captureArea.classList.toggle("locked", pointerLocked);
});

document.addEventListener("mousemove", (e) => {
  if (!pointerLocked) return;
  wsSend({ type: "mouse_move", dx: e.movementX, dy: e.movementY });
});

document.addEventListener("mousedown", (e) => {
  if (!pointerLocked) return;
  wsSend({ type: "mouse_button", buttons: e.buttons });
});

document.addEventListener("mouseup", (e) => {
  if (!pointerLocked) return;
  wsSend({ type: "mouse_button", buttons: e.buttons });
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

// ---- Init ----
wsConnect();
pollAtxState();
checkVideoStream();
setInterval(checkVideoStream, 5000);

#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "websockets>=12.0",
# ]
# ///
"""KVMD Mock Server.

A lightweight mock of the GL-KVM/PiKVM KVMD daemon for integration testing.
Provides:
  - HTTP server on --port (serves a test HTML page with control buttons)
  - WebSocket endpoint at /ws (receives JSON commands from browser)
  - Translates JSON commands to binary protocol packets via protocol.build_packet()
  - Writes packets to the virtual UART fd

This lets you test the full browser -> KVMD -> UART -> HID pipeline
without any hardware.

JSON message format from browser:
  {"type": "key", "keycode": 4, "modifier": 0, "state": true}
  {"type": "mouse_move", "dx": 10, "dy": 0}
  {"type": "mouse_button", "buttons": 1}
  {"type": "mouse_scroll", "delta": -1}
  {"type": "reset"}
"""

import argparse
import asyncio
import json
import os
import struct
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from threading import Thread

import websockets
from websockets.server import serve as ws_serve

from protocol import (
    CMD_KEY_DOWN,
    CMD_KEY_UP,
    CMD_MOUSE_MOVE,
    CMD_MOUSE_BUTTON,
    CMD_MOUSE_SCROLL,
    CMD_RESET,
    CMD_NAMES,
    build_packet,
)

# ---------------------------------------------------------------------------
# Test HTML page served at /
# ---------------------------------------------------------------------------

TEST_PAGE = """<!DOCTYPE html>
<html>
<head>
  <title>KVM Board - Mock UI</title>
  <style>
    body { font-family: monospace; background: #1a1a2e; color: #e0e0e0; margin: 0; padding: 20px; }
    h1 { color: #00d4ff; }
    .status { padding: 10px; background: #16213e; border-radius: 8px; margin: 10px 0; }
    .status.ok   { border-left: 4px solid #00ff88; }
    .status.warn { border-left: 4px solid #ffaa00; }
    .controls { margin-top: 20px; }
    button { background: #16213e; color: #e0e0e0; border: 1px solid #333; padding: 8px 16px;
             margin: 4px; cursor: pointer; border-radius: 4px; font-family: monospace; }
    button:hover { background: #1a3a5e; }
    #log { background: #0a0a1a; padding: 10px; border-radius: 8px; margin-top: 20px;
           max-height: 300px; overflow-y: auto; font-size: 12px; }
    .log-entry { margin: 2px 0; }
    #ws-status { font-size: 12px; padding: 4px 8px; border-radius: 4px; display: inline-block; }
    .ws-ok   { background: #00ff8833; color: #00ff88; }
    .ws-err  { background: #ff000033; color: #ff6666; }
  </style>
</head>
<body>
  <h1>KVM Board - Integration Simulator</h1>

  <div class="status ok">UART: Connected (virtual)</div>
  <div class="status ok">HID: ESP32-S3 Simulator Running</div>
  <div class="status warn">Video: Mock Test Pattern (no hardware)</div>

  <div>
    WebSocket: <span id="ws-status" class="ws-err">Disconnected</span>
  </div>

  <div class="controls">
    <h3>Test Controls</h3>
    <button onclick="sendKey(0x04, 0, 'A')">Send 'A'</button>
    <button onclick="sendKey(0x05, 0, 'B')">Send 'B'</button>
    <button onclick="sendKey(0x28, 0, 'Enter')">Send Enter</button>
    <button onclick="sendKey(0x29, 0, 'Escape')">Send Escape</button>
    <button onclick="sendMouseMove(10, 0)">Mouse Right</button>
    <button onclick="sendMouseMove(0, 10)">Mouse Down</button>
    <button onclick="sendClick(1)">Left Click</button>
    <button onclick="sendClick(2)">Right Click</button>
    <button onclick="sendReset()">Reset HID</button>
  </div>

  <div id="log"><div class="log-entry">Simulator ready.</div></div>

  <script>
    let ws = null;

    function connect() {
      ws = new WebSocket('ws://' + location.hostname + ':__WS_PORT__/ws');
      ws.onopen = () => {
        document.getElementById('ws-status').textContent = 'Connected';
        document.getElementById('ws-status').className = 'ws-ok';
        log('WebSocket connected');
      };
      ws.onclose = () => {
        document.getElementById('ws-status').textContent = 'Disconnected';
        document.getElementById('ws-status').className = 'ws-err';
        log('WebSocket disconnected — retrying in 2s');
        setTimeout(connect, 2000);
      };
      ws.onerror = (e) => { log('WebSocket error: ' + e); };
      ws.onmessage = (e) => { log('RX: ' + e.data); };
    }

    connect();

    function log(msg) {
      const el = document.getElementById('log');
      const entry = document.createElement('div');
      entry.className = 'log-entry';
      entry.textContent = new Date().toLocaleTimeString() + ' ' + msg;
      el.prepend(entry);
    }

    function send(obj) {
      if (!ws || ws.readyState !== WebSocket.OPEN) {
        log('ERROR: WebSocket not connected');
        return;
      }
      ws.send(JSON.stringify(obj));
    }

    function sendKey(code, modifier, name) {
      send({type: 'key', keycode: code, modifier: modifier || 0, state: true});
      log('TX: KEY_DOWN ' + name + ' (0x' + code.toString(16) + ')');
      setTimeout(() => {
        send({type: 'key', keycode: code, modifier: modifier || 0, state: false});
        log('TX: KEY_UP ' + name);
      }, 50);
    }

    function sendMouseMove(dx, dy) {
      send({type: 'mouse_move', dx: dx, dy: dy});
      log('TX: MOUSE_MOVE dx=' + dx + ' dy=' + dy);
    }

    function sendClick(btn) {
      send({type: 'mouse_button', buttons: btn});
      log('TX: MOUSE_BUTTON press ' + btn);
      setTimeout(() => {
        send({type: 'mouse_button', buttons: 0});
        log('TX: MOUSE_BUTTON release');
      }, 50);
    }

    function sendReset() {
      send({type: 'reset'});
      log('TX: RESET');
    }
  </script>
</body>
</html>
"""

# ---------------------------------------------------------------------------
# HTTP handler (serves the test page only)
# ---------------------------------------------------------------------------

class _PageHandler(BaseHTTPRequestHandler):
    html: str = ""

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = self.html.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, fmt, *args):
        # Suppress default access log noise; use our own print
        pass


def _run_http(port: int, html: str):
    _PageHandler.html = html
    server = HTTPServer(("", port), _PageHandler)
    print(f"HTTP server listening on http://localhost:{port}/")
    server.serve_forever()


# ---------------------------------------------------------------------------
# Protocol helpers
# ---------------------------------------------------------------------------

def _translate_message(msg: dict, uart_fd) -> str:
    """Translate a JSON message from the browser into a protocol packet and
    write it to the UART fd.  Returns a human-readable description."""
    t = msg.get("type")

    if t == "key":
        keycode  = int(msg.get("keycode",  0))
        modifier = int(msg.get("modifier", 0))
        state    = bool(msg.get("state", True))
        cmd = CMD_KEY_DOWN if state else CMD_KEY_UP
        payload = bytes([modifier, keycode])
        pkt = build_packet(cmd, payload)
        os.write(uart_fd, pkt)
        action = "KEY_DOWN" if state else "KEY_UP"
        return f"{action} keycode=0x{keycode:02X} modifier=0x{modifier:02X}"

    if t == "mouse_move":
        dx = int(msg.get("dx", 0))
        dy = int(msg.get("dy", 0))
        payload = struct.pack("<hh", dx, dy)
        pkt = build_packet(CMD_MOUSE_MOVE, payload)
        os.write(uart_fd, pkt)
        return f"MOUSE_MOVE dx={dx} dy={dy}"

    if t == "mouse_button":
        buttons = int(msg.get("buttons", 0))
        pkt = build_packet(CMD_MOUSE_BUTTON, bytes([buttons]))
        os.write(uart_fd, pkt)
        return f"MOUSE_BUTTON buttons=0x{buttons:02X}"

    if t == "mouse_scroll":
        delta = int(msg.get("delta", 0))
        pkt = build_packet(CMD_MOUSE_SCROLL, struct.pack("<b", delta))
        os.write(uart_fd, pkt)
        return f"MOUSE_SCROLL delta={delta}"

    if t == "reset":
        pkt = build_packet(CMD_RESET)
        os.write(uart_fd, pkt)
        return "RESET"

    return f"UNKNOWN type={t!r}"


# ---------------------------------------------------------------------------
# WebSocket handler
# ---------------------------------------------------------------------------

async def _ws_handler(websocket, uart_fd: int):
    addr = websocket.remote_address
    print(f"WebSocket client connected: {addr}")
    try:
        async for raw in websocket:
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError as e:
                print(f"  [WS] JSON parse error: {e}")
                await websocket.send(json.dumps({"error": str(e)}))
                continue

            ts = time.strftime("%H:%M:%S")
            try:
                desc = _translate_message(msg, uart_fd)
                print(f"[{ts}] WS -> UART: {desc}")
                await websocket.send(json.dumps({"ok": True, "cmd": desc}))
            except Exception as e:
                print(f"[{ts}] ERROR translating message: {e}")
                await websocket.send(json.dumps({"error": str(e)}))
    except websockets.exceptions.ConnectionClosedOK:
        pass
    except websockets.exceptions.ConnectionClosedError as e:
        print(f"  [WS] Connection closed with error: {e}")
    finally:
        print(f"WebSocket client disconnected: {addr}")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="KVMD Mock Server")
    parser.add_argument("--uart", required=True, help="Path to virtual UART device")
    parser.add_argument("--port", type=int, default=8080, help="HTTP UI port")
    parser.add_argument("--ws-port", type=int, default=8081, help="WebSocket port")
    args = parser.parse_args()

    # Wait for the UART device to appear
    print(f"Waiting for UART device: {args.uart}")
    while not os.path.exists(args.uart):
        time.sleep(0.1)
    uart_fd = os.open(args.uart, os.O_WRONLY | os.O_NOCTTY)
    print(f"UART opened: {args.uart}")

    # Build the HTML page, injecting the actual WebSocket port
    html = TEST_PAGE.replace("__WS_PORT__", str(args.ws_port))

    # Start HTTP server in a background thread
    http_thread = Thread(
        target=_run_http,
        args=(args.port, html),
        daemon=True,
    )
    http_thread.start()

    # Run the asyncio event loop for WebSocket
    async def _run_ws():
        handler = lambda ws: _ws_handler(ws, uart_fd)
        async with ws_serve(handler, "", args.ws_port):
            print(f"WebSocket server listening on ws://localhost:{args.ws_port}/ws")
            print(f"\nOpen http://localhost:{args.port}/ in your browser.")
            print("Press Ctrl+C to stop.\n")
            await asyncio.get_event_loop().create_future()  # run forever

    try:
        asyncio.run(_run_ws())
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        os.close(uart_fd)


if __name__ == "__main__":
    main()

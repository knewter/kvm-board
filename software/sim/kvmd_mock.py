#!/usr/bin/env python3
"""KVMD Mock Server.

A lightweight mock of the GL-KVM/PiKVM KVMD daemon for integration testing.
Provides:
  - Web UI on --port (serves a simple test page)
  - WebSocket endpoint for keyboard/mouse input
  - Sends HID commands over virtual UART to the ESP32 simulator
  - Mock video stream (color bars or test pattern via MJPEG)

This lets you test the full browser → KVMD → UART → HID pipeline
without any hardware.
"""

import argparse
import asyncio
import json
import os
import struct
import time
from http.server import HTTPServer, SimpleHTTPRequestHandler
from threading import Thread

CMD_KEY_DOWN = 0x01
CMD_KEY_UP = 0x02
CMD_MOUSE_MOVE = 0x03
CMD_MOUSE_BUTTON = 0x04
CMD_MOUSE_SCROLL = 0x05
CMD_RESET = 0x06


def compute_checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def build_packet(cmd_type: int, payload: bytes = b"") -> bytes:
    header = bytes([cmd_type, len(payload)])
    body = header + payload
    checksum = bytes([compute_checksum(body)])
    return body + checksum


class UARTSender:
    def __init__(self, uart_path: str):
        self.uart_path = uart_path
        self.fd = None

    def open(self):
        while not os.path.exists(self.uart_path):
            time.sleep(0.1)
        self.fd = open(self.uart_path, "wb", buffering=0)
        print(f"UART opened: {self.uart_path}")

    def send_key(self, keycode: int, down: bool):
        cmd = CMD_KEY_DOWN if down else CMD_KEY_UP
        pkt = build_packet(cmd, bytes([keycode]))
        self.fd.write(pkt)

    def send_mouse_move(self, dx: int, dy: int):
        payload = struct.pack("<hh", dx, dy)
        pkt = build_packet(CMD_MOUSE_MOVE, payload)
        self.fd.write(pkt)

    def send_mouse_button(self, buttons: int):
        pkt = build_packet(CMD_MOUSE_BUTTON, bytes([buttons]))
        self.fd.write(pkt)

    def send_mouse_scroll(self, delta: int):
        pkt = build_packet(CMD_MOUSE_SCROLL, struct.pack("<b", delta))
        self.fd.write(pkt)

    def send_reset(self):
        pkt = build_packet(CMD_RESET)
        self.fd.write(pkt)

    def close(self):
        if self.fd:
            self.fd.close()


TEST_PAGE = """<!DOCTYPE html>
<html>
<head>
  <title>KVM Board - Mock UI</title>
  <style>
    body { font-family: monospace; background: #1a1a2e; color: #e0e0e0; margin: 0; padding: 20px; }
    h1 { color: #00d4ff; }
    .status { padding: 10px; background: #16213e; border-radius: 8px; margin: 10px 0; }
    .status.ok { border-left: 4px solid #00ff88; }
    .status.warn { border-left: 4px solid #ffaa00; }
    #video { width: 640px; height: 480px; background: #000; border: 2px solid #333;
             display: flex; align-items: center; justify-content: center; color: #444; font-size: 24px; }
    .controls { margin-top: 20px; }
    button { background: #16213e; color: #e0e0e0; border: 1px solid #333; padding: 8px 16px;
             margin: 4px; cursor: pointer; border-radius: 4px; font-family: monospace; }
    button:hover { background: #1a3a5e; }
    #log { background: #0a0a1a; padding: 10px; border-radius: 8px; margin-top: 20px;
           max-height: 300px; overflow-y: auto; font-size: 12px; }
    .log-entry { margin: 2px 0; }
  </style>
</head>
<body>
  <h1>KVM Board - Integration Simulator</h1>

  <div class="status ok">UART: Connected (virtual)</div>
  <div class="status ok">HID: ESP32-S3 Simulator Running</div>
  <div class="status warn">Video: Mock Test Pattern (no hardware)</div>

  <div id="video">[ TEST PATTERN - No HDMI Capture ]</div>

  <div class="controls">
    <h3>Test Controls</h3>
    <button onclick="sendKey(0x04, 'A')">Send 'A'</button>
    <button onclick="sendKey(0x05, 'B')">Send 'B'</button>
    <button onclick="sendKey(0x28, 'Enter')">Send Enter</button>
    <button onclick="sendKey(0x29, 'Escape')">Send Escape</button>
    <button onclick="sendMouse(10, 0)">Mouse Right</button>
    <button onclick="sendMouse(0, 10)">Mouse Down</button>
    <button onclick="sendClick(1)">Left Click</button>
    <button onclick="sendClick(2)">Right Click</button>
    <button onclick="sendReset()">Reset HID</button>
  </div>

  <div id="log"><div class="log-entry">Simulator ready.</div></div>

  <script>
    const ws = new WebSocket(`ws://${location.host}/ws`);
    ws.onmessage = (e) => { log('RX: ' + e.data); };

    function log(msg) {
      const el = document.getElementById('log');
      const entry = document.createElement('div');
      entry.className = 'log-entry';
      entry.textContent = new Date().toLocaleTimeString() + ' ' + msg;
      el.prepend(entry);
    }

    function sendKey(code, name) {
      ws.send(JSON.stringify({type: 'key', keycode: code, state: true}));
      log('TX: KEY_DOWN ' + name + ' (0x' + code.toString(16) + ')');
      setTimeout(() => {
        ws.send(JSON.stringify({type: 'key', keycode: code, state: false}));
        log('TX: KEY_UP ' + name);
      }, 50);
    }

    function sendMouse(dx, dy) {
      ws.send(JSON.stringify({type: 'mouse_move', dx: dx, dy: dy}));
      log('TX: MOUSE_MOVE dx=' + dx + ' dy=' + dy);
    }

    function sendClick(btn) {
      ws.send(JSON.stringify({type: 'mouse_button', buttons: btn}));
      log('TX: MOUSE_BUTTON ' + btn);
      setTimeout(() => {
        ws.send(JSON.stringify({type: 'mouse_button', buttons: 0}));
      }, 50);
    }

    function sendReset() {
      ws.send(JSON.stringify({type: 'reset'}));
      log('TX: RESET');
    }
  </script>
</body>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description="KVMD Mock Server")
    parser.add_argument("--uart", required=True, help="Path to virtual UART device")
    parser.add_argument("--port", type=int, default=8080, help="Web UI port")
    args = parser.parse_args()

    uart = UARTSender(args.uart)
    uart.open()

    # For a full implementation, this would use aiohttp or similar
    # with proper WebSocket support. This stub demonstrates the architecture.
    print(f"KVMD Mock running on http://localhost:{args.port}")
    print(f"UART sending to: {args.uart}")
    print("This is a stub — full WebSocket implementation TODO")
    print("Press Ctrl+C to stop.")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        uart.close()
        print("\nStopped.")


if __name__ == "__main__":
    main()

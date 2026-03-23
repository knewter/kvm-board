#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""ESP32-S3 HID → QEMU QMP Bridge.

Reads HID commands from a virtual UART (socat pty) — exactly as the real
ESP32-S3 firmware would — and injects them into a QEMU VM via QMP.

This replaces hid_sim.py in full simulation mode. Instead of just logging
HID reports, it actually drives a VM, closing the sim ↔ hardware gap:

  KVMD → UART (protocol.py) → [this bridge] → QMP → QEMU VM
                                                        ↓
  KVMD ← MJPEG ← VNC ←────────────────────────── QEMU VNC

The UART protocol is identical to what the real ESP32 receives. The QMP
injection is the simulation substitute for USB HID output.
"""
import argparse
import asyncio
import json
import logging
import os
import struct
import time

from protocol import (
    CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON,
    CMD_MOUSE_SCROLL, CMD_RESET, CMD_NAMES, parse_packet,
)

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(name)s] %(message)s")
log = logging.getLogger("hid-qemu-bridge")

# USB HID keycode → QEMU qcode (same map as qemu_hid.py)
HID_TO_QCODE = {
    0x04: "a", 0x05: "b", 0x06: "c", 0x07: "d", 0x08: "e",
    0x09: "f", 0x0A: "g", 0x0B: "h", 0x0C: "i", 0x0D: "j",
    0x0E: "k", 0x0F: "l", 0x10: "m", 0x11: "n", 0x12: "o",
    0x13: "p", 0x14: "q", 0x15: "r", 0x16: "s", 0x17: "t",
    0x18: "u", 0x19: "v", 0x1A: "w", 0x1B: "x", 0x1C: "y",
    0x1D: "z", 0x1E: "1", 0x1F: "2", 0x20: "3", 0x21: "4",
    0x22: "5", 0x23: "6", 0x24: "7", 0x25: "8", 0x26: "9",
    0x27: "0", 0x28: "ret", 0x29: "esc", 0x2A: "backspace",
    0x2B: "tab", 0x2C: "spc", 0x2D: "minus", 0x2E: "equal",
    0x2F: "bracket_left", 0x30: "bracket_right", 0x31: "backslash",
    0x33: "semicolon", 0x34: "apostrophe", 0x35: "grave_accent",
    0x36: "comma", 0x37: "dot", 0x38: "slash",
    0x39: "caps_lock", 0x3A: "f1", 0x3B: "f2", 0x3C: "f3",
    0x3D: "f4", 0x3E: "f5", 0x3F: "f6", 0x40: "f7",
    0x41: "f8", 0x42: "f9", 0x43: "f10", 0x44: "f11", 0x45: "f12",
    0x49: "insert", 0x4A: "home", 0x4B: "pgup", 0x4C: "delete",
    0x4D: "end", 0x4E: "pgdn", 0x4F: "right", 0x50: "left",
    0x51: "down", 0x52: "up",
}

MOD_QCODES = {
    0x01: "ctrl", 0x02: "shift", 0x04: "alt", 0x08: "meta_l",
    0x10: "ctrl_r", 0x20: "shift_r", 0x40: "alt_r", 0x80: "meta_r",
}

MOUSE_BUTTONS = {0x01: "left", 0x02: "right", 0x04: "middle"}


class QMPClient:
    def __init__(self, socket_path: str):
        self._path = socket_path
        self._reader = None
        self._writer = None
        self._lock = asyncio.Lock()

    async def connect(self):
        self._reader, self._writer = await asyncio.open_unix_connection(self._path)
        await self._reader.readline()  # greeting
        await self._execute({"execute": "qmp_capabilities"})
        log.info(f"QMP connected: {self._path}")

    async def _execute(self, cmd: dict) -> dict:
        async with self._lock:
            self._writer.write(json.dumps(cmd).encode() + b"\n")
            await self._writer.drain()
            while True:
                try:
                    line = await asyncio.wait_for(self._reader.readline(), timeout=5.0)
                except asyncio.TimeoutError:
                    return {"error": "timeout"}
                if not line:
                    return {"error": "closed"}
                resp = json.loads(line)
                if "return" in resp or "error" in resp:
                    return resp

    async def input_send(self, events: list[dict]):
        await self._execute({
            "execute": "input-send-event",
            "arguments": {"events": events},
        })


class HIDQEMUBridge:
    """Receives UART protocol packets and injects into QEMU via QMP."""

    def __init__(self, qmp: QMPClient):
        self._qmp = qmp
        self._pressed_buttons = 0

    async def handle_command(self, cmd_type: int, payload: bytes):
        ts = time.strftime("%H:%M:%S")
        name = CMD_NAMES.get(cmd_type, f"0x{cmd_type:02X}")

        if cmd_type == CMD_KEY_DOWN:
            modifier = payload[0] if len(payload) >= 1 else 0
            keycode = payload[1] if len(payload) >= 2 else 0
            events = []
            for bit, qc in MOD_QCODES.items():
                if modifier & bit:
                    events.append({"type": "key", "data": {"down": True, "key": {"type": "qcode", "data": qc}}})
            qc = HID_TO_QCODE.get(keycode)
            if qc:
                events.append({"type": "key", "data": {"down": True, "key": {"type": "qcode", "data": qc}}})
            if events:
                await self._qmp.input_send(events)
                log.info(f"[{ts}] KEY_DOWN → {[e['data']['key']['data'] for e in events]}")

        elif cmd_type == CMD_KEY_UP:
            modifier = payload[0] if len(payload) >= 1 else 0
            keycode = payload[1] if len(payload) >= 2 else 0
            events = []
            qc = HID_TO_QCODE.get(keycode)
            if qc:
                events.append({"type": "key", "data": {"down": False, "key": {"type": "qcode", "data": qc}}})
            for bit, qc in MOD_QCODES.items():
                if modifier & bit:
                    events.append({"type": "key", "data": {"down": False, "key": {"type": "qcode", "data": qc}}})
            if events:
                await self._qmp.input_send(events)

        elif cmd_type == CMD_MOUSE_MOVE:
            if len(payload) >= 4:
                dx, dy = struct.unpack("<hh", payload[:4])
                await self._qmp.input_send([
                    {"type": "rel", "data": {"axis": "x", "value": dx}},
                    {"type": "rel", "data": {"axis": "y", "value": dy}},
                ])

        elif cmd_type == CMD_MOUSE_BUTTON:
            buttons = payload[0] if len(payload) >= 1 else 0
            events = []
            for mask, name in MOUSE_BUTTONS.items():
                pressed = bool(buttons & mask)
                was = bool(self._pressed_buttons & mask)
                if pressed != was:
                    events.append({"type": "btn", "data": {"down": pressed, "button": name}})
            self._pressed_buttons = buttons
            if events:
                await self._qmp.input_send(events)
                log.info(f"[{ts}] MOUSE_BTN → {[e['data'] for e in events]}")

        elif cmd_type == CMD_MOUSE_SCROLL:
            if len(payload) >= 1:
                delta = struct.unpack("<b", payload[:1])[0]
                btn = "wheel-down" if delta > 0 else "wheel-up"
                for _ in range(abs(delta)):
                    await self._qmp.input_send([
                        {"type": "btn", "data": {"down": True, "button": btn}},
                        {"type": "btn", "data": {"down": False, "button": btn}},
                    ])

        elif cmd_type == CMD_RESET:
            self._pressed_buttons = 0
            log.info(f"[{ts}] RESET")


async def uart_read_loop(uart_fd: int, bridge: HIDQEMUBridge):
    """Read bytes from UART, parse protocol packets, dispatch to bridge."""
    buf = bytearray()
    loop = asyncio.get_event_loop()

    while True:
        try:
            data = await loop.run_in_executor(None, os.read, uart_fd, 64)
        except OSError:
            await asyncio.sleep(0.01)
            continue

        if not data:
            await asyncio.sleep(0.005)
            continue

        buf.extend(data)

        while len(buf) >= 3:
            length = buf[1]
            pkt_size = 2 + length + 1
            if len(buf) < pkt_size:
                break
            raw = bytes(buf[:pkt_size])
            pkt = parse_packet(raw)
            if pkt is None:
                buf = buf[1:]
                continue
            await bridge.handle_command(pkt["type"], pkt["payload"])
            buf = buf[pkt_size:]


async def main_async(uart_path: str, qmp_path: str):
    log.info(f"Waiting for UART: {uart_path}")
    while not os.path.exists(uart_path):
        await asyncio.sleep(0.1)

    uart_fd = os.open(uart_path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    log.info(f"UART opened: {uart_path}")

    qmp = QMPClient(qmp_path)
    await qmp.connect()

    bridge = HIDQEMUBridge(qmp)
    log.info("Bridge running: UART protocol → QMP input injection")

    await uart_read_loop(uart_fd, bridge)


def main():
    parser = argparse.ArgumentParser(description="ESP32 HID → QEMU QMP Bridge")
    parser.add_argument("--uart", required=True, help="UART device path (socat pty)")
    parser.add_argument("--qmp", required=True, help="QEMU QMP unix socket path")
    args = parser.parse_args()

    try:
        asyncio.run(main_async(args.uart, args.qmp))
    except KeyboardInterrupt:
        log.info("Stopped.")


if __name__ == "__main__":
    main()

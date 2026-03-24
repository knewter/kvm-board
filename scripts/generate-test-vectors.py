#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# ///
"""Generate test vectors from protocol.py for Rust cross-validation."""
import json, struct, sys, os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'software', 'sim'))
from protocol import build_packet, CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON, CMD_MOUSE_SCROLL, CMD_RESET

vectors = {
    "parse": [
        {"input": list(build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))), "expected": {"type": "KeyDown", "modifier": 0, "keycode": 4}},
        {"input": list(build_packet(CMD_KEY_DOWN, bytes([0x02, 0x1A]))), "expected": {"type": "KeyDown", "modifier": 2, "keycode": 26}},
        {"input": list(build_packet(CMD_KEY_UP, b"")), "expected": {"type": "KeyUp"}},
        {"input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", -100, 50))), "expected": {"type": "MouseMove", "dx": -100, "dy": 50}},
        {"input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", 0, 0))), "expected": {"type": "MouseMove", "dx": 0, "dy": 0}},
        {"input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", 32767, -32768))), "expected": {"type": "MouseMove", "dx": 32767, "dy": -32768}},
        {"input": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x01]))), "expected": {"type": "MouseButton", "buttons": 1}},
        {"input": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x07]))), "expected": {"type": "MouseButton", "buttons": 7}},
        {"input": list(build_packet(CMD_MOUSE_SCROLL, bytes([0x01]))), "expected": {"type": "MouseScroll", "delta": 1}},
        {"input": list(build_packet(CMD_MOUSE_SCROLL, bytes([0xFF]))), "expected": {"type": "MouseScroll", "delta": -1}},
        {"input": list(build_packet(CMD_RESET, b"")), "expected": {"type": "Reset"}},
    ],
    "build": [
        {"command": {"type": "KeyDown", "modifier": 0, "keycode": 4}, "expected": list(build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04])))},
        {"command": {"type": "KeyUp"}, "expected": list(build_packet(CMD_KEY_UP, b""))},
        {"command": {"type": "MouseMove", "dx": -100, "dy": 50}, "expected": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", -100, 50)))},
        {"command": {"type": "MouseButton", "buttons": 3}, "expected": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x03])))},
        {"command": {"type": "MouseScroll", "delta": -1}, "expected": list(build_packet(CMD_MOUSE_SCROLL, bytes([0xFF])))},
        {"command": {"type": "Reset"}, "expected": list(build_packet(CMD_RESET, b""))},
    ]
}

out_path = os.path.join(os.path.dirname(__file__), '..', 'firmware', 'esp32-hid-rs', 'test-vectors', 'protocol.json')
os.makedirs(os.path.dirname(out_path), exist_ok=True)
with open(out_path, 'w') as f:
    json.dump(vectors, f, indent=2)
print(f"Generated {len(vectors['parse'])} parse + {len(vectors['build'])} build vectors -> {out_path}")

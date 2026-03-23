#!/usr/bin/env python3
"""ESP32-S3 HID Protocol Simulator.

Reads HID commands from a virtual UART (socat pty) and simulates
what the real ESP32-S3 firmware would do: parse the command, generate
a USB HID report, and log it.

This lets you test the full KVMD → UART → HID pipeline without hardware.

Protocol (matching firmware/esp32-hid):
  [type:1][length:1][payload:N][checksum:1]

Types:
  0x01 = KEY_DOWN
  0x02 = KEY_UP
  0x03 = MOUSE_MOVE (payload: dx:2, dy:2)
  0x04 = MOUSE_BUTTON (payload: buttons:1)
  0x05 = MOUSE_SCROLL (payload: delta:1)
  0x06 = RESET
"""

import argparse
import os
import struct
import sys
import time

CMD_TYPES = {
    0x01: "KEY_DOWN",
    0x02: "KEY_UP",
    0x03: "MOUSE_MOVE",
    0x04: "MOUSE_BUTTON",
    0x05: "MOUSE_SCROLL",
    0x06: "RESET",
}

# USB HID keyboard modifier keys
MODIFIERS = {
    0xE0: "L_CTRL",
    0xE1: "L_SHIFT",
    0xE2: "L_ALT",
    0xE3: "L_GUI",
    0xE4: "R_CTRL",
    0xE5: "R_SHIFT",
    0xE6: "R_ALT",
    0xE7: "R_GUI",
}


def compute_checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def parse_command(data: bytes) -> dict | None:
    if len(data) < 3:
        return None

    cmd_type = data[0]
    length = data[1]
    if len(data) < 2 + length + 1:
        return None

    payload = data[2 : 2 + length]
    checksum = data[2 + length]
    expected = compute_checksum(data[: 2 + length])

    if checksum != expected:
        print(f"  CHECKSUM ERROR: got 0x{checksum:02X}, expected 0x{expected:02X}")
        return None

    return {
        "type": CMD_TYPES.get(cmd_type, f"UNKNOWN(0x{cmd_type:02X})"),
        "type_id": cmd_type,
        "payload": payload,
    }


def format_hid_report(cmd: dict) -> str:
    t = cmd["type_id"]
    p = cmd["payload"]

    if t in (0x01, 0x02):
        keycode = p[0] if p else 0
        mod = MODIFIERS.get(keycode, f"0x{keycode:02X}")
        action = "PRESS" if t == 0x01 else "RELEASE"
        return f"KB {action}: {mod}"

    if t == 0x03 and len(p) >= 4:
        dx = struct.unpack("<h", p[0:2])[0]
        dy = struct.unpack("<h", p[2:4])[0]
        return f"MOUSE MOVE: dx={dx}, dy={dy}"

    if t == 0x04 and len(p) >= 1:
        buttons = p[0]
        btns = []
        if buttons & 0x01:
            btns.append("LEFT")
        if buttons & 0x02:
            btns.append("RIGHT")
        if buttons & 0x04:
            btns.append("MIDDLE")
        return f"MOUSE BUTTON: {', '.join(btns) or 'NONE'}"

    if t == 0x05 and len(p) >= 1:
        delta = struct.unpack("<b", p[0:1])[0]
        return f"MOUSE SCROLL: delta={delta}"

    if t == 0x06:
        return "DEVICE RESET"

    return f"RAW: {p.hex()}"


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 HID Protocol Simulator")
    parser.add_argument("--uart", required=True, help="Path to virtual UART device")
    args = parser.parse_args()

    print(f"HID Simulator listening on {args.uart}")
    print("Waiting for commands...\n")

    while not os.path.exists(args.uart):
        time.sleep(0.1)

    with open(args.uart, "rb") as uart:
        buf = bytearray()
        while True:
            data = uart.read(1)
            if not data:
                time.sleep(0.01)
                continue

            buf.extend(data)

            if len(buf) >= 3:
                length = buf[1]
                packet_size = 2 + length + 1
                if len(buf) >= packet_size:
                    cmd = parse_command(bytes(buf[:packet_size]))
                    if cmd:
                        report = format_hid_report(cmd)
                        ts = time.strftime("%H:%M:%S")
                        print(f"[{ts}] {cmd['type']:15s} → {report}")
                    buf = buf[packet_size:]


if __name__ == "__main__":
    main()

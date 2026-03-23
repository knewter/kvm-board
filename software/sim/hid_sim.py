#!/usr/bin/env python3
"""ESP32-S3 HID Protocol Simulator.

Reads HID commands from a virtual UART (socat pty) and simulates
what the real ESP32-S3 firmware would do: parse the command, generate
a USB HID report, and log it.

This lets you test the full KVMD -> UART -> HID pipeline without hardware.
"""

import argparse
import os
import struct
import sys
import time

from protocol import (
    CMD_KEY_DOWN,
    CMD_KEY_UP,
    CMD_MOUSE_MOVE,
    CMD_MOUSE_BUTTON,
    CMD_MOUSE_SCROLL,
    CMD_RESET,
    CMD_NAMES,
    parse_packet,
    compute_checksum,
)

# KEY_DOWN/KEY_UP payload: [modifier:1][keycode:1]
# modifier byte bit-flags (USB HID spec)
MODIFIER_NAMES = {
    0x01: "L_CTRL",
    0x02: "L_SHIFT",
    0x04: "L_ALT",
    0x08: "L_GUI",
    0x10: "R_CTRL",
    0x20: "R_SHIFT",
    0x40: "R_ALT",
    0x80: "R_GUI",
}


def format_modifiers(mod_byte: int) -> str:
    if mod_byte == 0:
        return "NONE"
    active = [name for bit, name in MODIFIER_NAMES.items() if mod_byte & bit]
    return "+".join(active)


def format_hid_report(packet: dict) -> str:
    t = packet["type"]
    p = packet["payload"]

    if t in (CMD_KEY_DOWN, CMD_KEY_UP):
        modifier = p[0] if len(p) >= 1 else 0
        keycode = p[1] if len(p) >= 2 else 0
        action = "PRESS" if t == CMD_KEY_DOWN else "RELEASE"
        mod_str = format_modifiers(modifier)
        return f"KB {action}: keycode=0x{keycode:02X} modifier={mod_str}"

    if t == CMD_MOUSE_MOVE:
        if len(p) >= 4:
            dx, dy = struct.unpack("<hh", p[0:4])
        elif len(p) >= 2:
            dx, dy = struct.unpack("<hh", p[0:2] + b"\x00\x00")
        else:
            dx, dy = 0, 0
        return f"MOUSE MOVE: dx={dx}, dy={dy}"

    if t == CMD_MOUSE_BUTTON:
        buttons = p[0] if len(p) >= 1 else 0
        btns = []
        if buttons & 0x01:
            btns.append("LEFT")
        if buttons & 0x02:
            btns.append("RIGHT")
        if buttons & 0x04:
            btns.append("MIDDLE")
        return f"MOUSE BUTTON: {', '.join(btns) or 'NONE'}"

    if t == CMD_MOUSE_SCROLL:
        delta = struct.unpack("<b", p[0:1])[0] if len(p) >= 1 else 0
        return f"MOUSE SCROLL: delta={delta}"

    if t == CMD_RESET:
        return "DEVICE RESET"

    return f"RAW: {p.hex()}"


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 HID Protocol Simulator")
    parser.add_argument("--uart", required=True, help="Path to virtual UART device")
    args = parser.parse_args()

    print(f"HID Simulator listening on {args.uart}")
    print("Waiting for device...\n")

    while not os.path.exists(args.uart):
        time.sleep(0.1)

    fd = os.open(args.uart, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    print(f"Device ready: {args.uart}\n")

    buf = bytearray()
    try:
        while True:
            try:
                data = os.read(fd, 64)
            except BlockingIOError:
                time.sleep(0.005)
                continue

            if not data:
                time.sleep(0.005)
                continue

            buf.extend(data)

            # Attempt to parse complete packets from the accumulated buffer
            while len(buf) >= 3:
                length = buf[1]
                packet_size = 2 + length + 1
                if len(buf) < packet_size:
                    break

                raw = bytes(buf[:packet_size])
                packet = parse_packet(raw)
                if packet is None:
                    # Checksum mismatch or bad packet — log and skip one byte
                    print(
                        f"[{time.strftime('%H:%M:%S')}] BAD PACKET (checksum error): "
                        f"{raw.hex()}"
                    )
                    buf = buf[1:]
                    continue

                cmd_name = CMD_NAMES.get(packet["type"], f"UNKNOWN(0x{packet['type']:02X})")
                report = format_hid_report(packet)
                ts = time.strftime("%H:%M:%S")
                print(f"[{ts}] {cmd_name:15s} -> {report}")

                buf = buf[packet_size:]

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()

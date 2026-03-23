"""UART protocol shared between KVMD and ESP32-S3 HID bridge.

Packet format: [type:1][length:1][payload:0-255][checksum:1]
Checksum: sum of all bytes before checksum, masked to 8 bits.
"""
import struct

CMD_KEY_DOWN      = 0x01
CMD_KEY_UP        = 0x02
CMD_MOUSE_MOVE    = 0x03
CMD_MOUSE_BUTTON  = 0x04
CMD_MOUSE_SCROLL  = 0x05
CMD_RESET         = 0x06

CMD_NAMES = {
    CMD_KEY_DOWN: "KEY_DOWN",
    CMD_KEY_UP: "KEY_UP",
    CMD_MOUSE_MOVE: "MOUSE_MOVE",
    CMD_MOUSE_BUTTON: "MOUSE_BUTTON",
    CMD_MOUSE_SCROLL: "MOUSE_SCROLL",
    CMD_RESET: "RESET",
}

def compute_checksum(data: bytes) -> int:
    return sum(data) & 0xFF

def build_packet(cmd_type: int, payload: bytes = b"") -> bytes:
    header = bytes([cmd_type, len(payload)])
    body = header + payload
    return body + bytes([compute_checksum(body)])

def parse_packet(data: bytes) -> dict | None:
    if len(data) < 3:
        return None
    cmd_type = data[0]
    length = data[1]
    if len(data) < 2 + length + 1:
        return None
    payload = data[2:2 + length]
    checksum = data[2 + length]
    if checksum != compute_checksum(data[:2 + length]):
        return None
    return {"type": cmd_type, "payload": payload}

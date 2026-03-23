import pytest
from protocol import (
    CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON,
    CMD_MOUSE_SCROLL, CMD_RESET, build_packet, parse_packet,
    compute_checksum,
)

def test_build_key_down():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    assert len(pkt) == 5
    assert pkt[0] == CMD_KEY_DOWN
    assert pkt[1] == 2
    assert pkt[2] == 0x00
    assert pkt[3] == 0x04

def test_roundtrip_key():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    cmd = parse_packet(pkt)
    assert cmd is not None
    assert cmd["type"] == CMD_KEY_DOWN
    assert cmd["payload"] == bytes([0x00, 0x04])

def test_roundtrip_mouse_move():
    import struct
    payload = struct.pack("<hh", -100, 50)
    pkt = build_packet(CMD_MOUSE_MOVE, payload)
    cmd = parse_packet(pkt)
    assert cmd["type"] == CMD_MOUSE_MOVE
    dx, dy = struct.unpack("<hh", cmd["payload"])
    assert dx == -100
    assert dy == 50

def test_roundtrip_reset():
    pkt = build_packet(CMD_RESET, b"")
    cmd = parse_packet(pkt)
    assert cmd["type"] == CMD_RESET
    assert cmd["payload"] == b""

def test_bad_checksum():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    bad = pkt[:-1] + bytes([pkt[-1] ^ 0xFF])
    cmd = parse_packet(bad)
    assert cmd is None

def test_short_packet():
    assert parse_packet(b"\x01") is None
    assert parse_packet(b"\x01\x01") is None

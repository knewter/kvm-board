"""Tests for the HID backend using a PTY master/slave pair."""
import os
import struct
import sys
import termios
import tty

import pytest

# Allow importing the protocol module from the sim directory
_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_TESTS_DIR, "../../sim"))
from protocol import (
    CMD_KEY_DOWN,
    CMD_KEY_UP,
    CMD_MOUSE_BUTTON,
    CMD_MOUSE_MOVE,
    CMD_MOUSE_SCROLL,
    CMD_RESET,
    parse_packet,
)

sys.path.insert(0, os.path.join(_TESTS_DIR, ".."))
from kvmd.hid import HIDBackend


@pytest.fixture
def pty_pair():
    """Create a PTY master/slave pair in raw mode; yield (master_fd, slave_path); clean up after."""
    master_fd, slave_fd = os.openpty()
    # Put both ends into raw mode so binary payloads are not mangled
    # (PTY canonical mode translates \n -> \r\n, which corrupts binary data).
    tty.setraw(master_fd)
    tty.setraw(slave_fd)
    slave_path = os.ttyname(slave_fd)
    os.close(slave_fd)  # HIDBackend will open the slave itself
    yield master_fd, slave_path
    os.close(master_fd)


def _read_packet(master_fd: int, max_bytes: int = 64) -> dict:
    """Read bytes from master fd and parse the first packet."""
    data = os.read(master_fd, max_bytes)
    packet = parse_packet(data)
    assert packet is not None, f"Failed to parse packet from bytes: {data!r}"
    return packet


@pytest.mark.asyncio
async def test_key_press(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.key_press(keycode=0x04, modifier=0x01)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_KEY_DOWN
        assert packet["payload"] == bytes([0x01, 0x04])
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_key_press_default_modifier(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.key_press(keycode=0x28)  # Enter key, no modifier
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_KEY_DOWN
        assert packet["payload"] == bytes([0x00, 0x28])
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_key_release(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.key_release(keycode=0x04, modifier=0x01)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_KEY_UP
        assert packet["payload"] == bytes([0x01, 0x04])
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_key_release_default_modifier(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.key_release(keycode=0x28)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_KEY_UP
        assert packet["payload"] == bytes([0x00, 0x28])
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_mouse_move(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.mouse_move(dx=10, dy=-5)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_MOUSE_MOVE
        assert packet["payload"] == struct.pack("<hh", 10, -5)
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_mouse_button(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.mouse_button(buttons=0x01)  # left button
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_MOUSE_BUTTON
        assert packet["payload"] == bytes([0x01])
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_mouse_scroll(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.mouse_scroll(delta=3)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_MOUSE_SCROLL
        assert packet["payload"] == struct.pack("<b", 3)
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_mouse_scroll_negative(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.mouse_scroll(delta=-2)
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_MOUSE_SCROLL
        assert packet["payload"] == struct.pack("<b", -2)
    finally:
        await hid.disconnect()


@pytest.mark.asyncio
async def test_reset(pty_pair):
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path, baud_rate=115200)
    await hid.connect()
    try:
        await hid.reset()
        packet = _read_packet(master_fd)
        assert packet["type"] == CMD_RESET
        assert packet["payload"] == b""
    finally:
        await hid.disconnect()

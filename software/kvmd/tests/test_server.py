"""Tests for the aiohttp web server and WebSocket handler."""
import json
import os
import sys
import termios
import tty

import pytest
from aiohttp import WSMsgType

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
# Must insert sim path before importing kvmd.hid so its `from protocol import ...` resolves
sys.path.insert(0, os.path.join(_TESTS_DIR, "../../sim"))
sys.path.insert(0, os.path.join(_TESTS_DIR, ".."))
from kvmd.hid import HIDBackend
from kvmd.atx import MockATXBackend
from kvmd.server import create_app

# Import protocol constants so we can decode what arrives on the pty master
from protocol import CMD_KEY_DOWN, parse_packet  # noqa: E402 (path already inserted above)


@pytest.fixture
def pty_pair():
    """Create a PTY master/slave pair in raw mode; yield (master_fd, slave_path)."""
    master_fd, slave_fd = os.openpty()
    tty.setraw(master_fd)
    tty.setraw(slave_fd)
    slave_path = os.ttyname(slave_fd)
    os.close(slave_fd)
    yield master_fd, slave_path
    os.close(master_fd)


@pytest.fixture
async def app_client(pty_pair, aiohttp_client):
    """Create a test app client with a real HIDBackend and MockATXBackend."""
    master_fd, slave_path = pty_pair
    hid = HIDBackend(uart_path=slave_path)
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)
    yield client, master_fd, hid
    await hid.disconnect()


async def test_index_page(app_client):
    """GET / returns 200 and body contains 'KVM'."""
    client, master_fd, hid = app_client
    resp = await client.get("/")
    assert resp.status == 200
    text = await resp.text()
    assert "KVM" in text


async def test_websocket_key_press(app_client):
    """WebSocket key message causes a CMD_KEY_DOWN packet on the pty master."""
    client, master_fd, hid = app_client
    async with client.ws_connect("/ws") as ws:
        await ws.send_json({"type": "key", "keycode": 0x04, "modifier": 0x01, "state": True})
        reply = await ws.receive_json()
        assert reply.get("ok") is True

    # Read from the pty master and verify the HID packet
    data = os.read(master_fd, 64)
    packet = parse_packet(data)
    assert packet is not None
    assert packet["type"] == CMD_KEY_DOWN
    assert packet["payload"] == bytes([0x01, 0x04])


async def test_atx_state_endpoint(app_client):
    """GET /api/atx returns JSON with power_led key."""
    client, master_fd, hid = app_client
    resp = await client.get("/api/atx")
    assert resp.status == 200
    data = await resp.json()
    assert "power_led" in data
    assert data["power_led"] is False
    assert "hdd_led" in data

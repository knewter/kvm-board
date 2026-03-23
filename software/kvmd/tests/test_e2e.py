import os
import struct
import sys
import tty
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'sim'))
from protocol import parse_packet, CMD_KEY_DOWN, CMD_MOUSE_MOVE

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from kvmd.hid import HIDBackend
from kvmd.atx import MockATXBackend
from kvmd.server import create_app

@pytest.fixture
def pty_pair():
    master, slave = os.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    yield master, slave
    os.close(master)
    os.close(slave)

@pytest.mark.asyncio
async def test_e2e_key_press_via_websocket(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)

    ws = await client.ws_connect("/ws")
    await ws.send_json({"type": "key", "keycode": 0x04, "modifier": 0, "state": True})
    resp = await ws.receive_json()
    assert resp.get("ok") is True

    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt is not None
    assert pkt["type"] == CMD_KEY_DOWN
    assert pkt["payload"] == bytes([0x00, 0x04])

    await ws.close()
    await hid.disconnect()

@pytest.mark.asyncio
async def test_e2e_mouse_move_via_websocket(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)

    ws = await client.ws_connect("/ws")
    await ws.send_json({"type": "mouse_move", "dx": 42, "dy": -17})
    resp = await ws.receive_json()
    assert resp.get("ok") is True

    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt["type"] == CMD_MOUSE_MOVE
    dx, dy = struct.unpack("<hh", pkt["payload"])
    assert dx == 42
    assert dy == -17

    await ws.close()
    await hid.disconnect()

@pytest.mark.asyncio
async def test_e2e_atx_power(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)

    resp = await client.post("/api/atx/power")
    assert resp.status == 200
    state = await (await client.get("/api/atx")).json()
    assert state["power_led"] is True

    await hid.disconnect()

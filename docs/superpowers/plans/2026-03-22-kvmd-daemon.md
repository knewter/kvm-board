# KVM Daemon (kvmd) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a lightweight KVM daemon that serves a web UI, handles keyboard/mouse/ATX via WebSocket, sends HID commands to the ESP32-S3 over UART, and runs in both simulation mode (socat ptys) and hardware mode (real UART + GPIO).

**Architecture:** Python asyncio daemon with aiohttp for HTTP/WebSocket. Modular backends for HID (UART to ESP32), ATX (GPIO or mock), and video (uStreamer proxy or mock). Shares the `protocol.py` module from Plan 1 for UART framing. Runs as a single process with `mise run kvmd` (simulation) or as a systemd service on the Duo S.

**Tech Stack:** Python 3.12, aiohttp, asyncio, pyserial-asyncio, jinja2

**Spec:** `docs/superpowers/specs/2026-03-22-kvm-board-design.md`

---

## File Structure

```
software/kvmd/
├── kvmd/
│   ├── __init__.py
│   ├── server.py           # aiohttp app, routes, WebSocket handler
│   ├── hid.py              # HID backend — sends commands over UART via protocol module
│   ├── atx.py              # ATX backend — GPIO control (power, reset, LED sense)
│   ├── msd.py              # Mass storage device — USB gadget configfs stub
│   └── config.py           # Configuration loading (YAML or CLI args)
├── web/
│   ├── index.html          # Main KVM web UI
│   └── static/
│       ├── kvm.js          # WebSocket client, keyboard/mouse capture
│       └── kvm.css         # Styling
├── tests/
│   ├── test_hid.py         # HID backend tests (mock UART)
│   ├── test_atx.py         # ATX backend tests (mock GPIO)
│   └── test_server.py      # WebSocket integration tests
├── requirements.txt
└── run.py                  # Entry point
```

---

### Task 1: Project Setup + HID Backend

**Files:**
- Create: `software/kvmd/kvmd/__init__.py`
- Create: `software/kvmd/kvmd/hid.py`
- Create: `software/kvmd/tests/test_hid.py`
- Create: `software/kvmd/requirements.txt`

- [ ] **Step 1: Write HID backend tests**

```python
# software/kvmd/tests/test_hid.py
import asyncio
import os
import struct
import pytest
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'sim'))
from protocol import parse_packet, CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON, CMD_RESET

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from kvmd.hid import HIDBackend

@pytest.fixture
def pty_pair():
    master, slave = os.openpty()
    yield master, slave
    os.close(master)
    os.close(slave)

@pytest.mark.asyncio
async def test_key_press(pty_pair):
    master, slave = pty_pair
    path = os.ttyname(slave)
    hid = HIDBackend(uart_path=path, baud_rate=115200)
    await hid.connect()
    await hid.key_press(keycode=0x04, modifier=0x00)
    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt is not None
    assert pkt["type"] == CMD_KEY_DOWN
    assert pkt["payload"] == bytes([0x00, 0x04])
    await hid.disconnect()

@pytest.mark.asyncio
async def test_key_release(pty_pair):
    master, slave = pty_pair
    path = os.ttyname(slave)
    hid = HIDBackend(uart_path=path, baud_rate=115200)
    await hid.connect()
    await hid.key_release(keycode=0x04, modifier=0x00)
    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt is not None
    assert pkt["type"] == CMD_KEY_UP
    await hid.disconnect()

@pytest.mark.asyncio
async def test_mouse_move(pty_pair):
    master, slave = pty_pair
    path = os.ttyname(slave)
    hid = HIDBackend(uart_path=path, baud_rate=115200)
    await hid.connect()
    await hid.mouse_move(dx=-50, dy=100)
    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt["type"] == CMD_MOUSE_MOVE
    dx, dy = struct.unpack("<hh", pkt["payload"])
    assert dx == -50
    assert dy == 100
    await hid.disconnect()

@pytest.mark.asyncio
async def test_mouse_button(pty_pair):
    master, slave = pty_pair
    path = os.ttyname(slave)
    hid = HIDBackend(uart_path=path, baud_rate=115200)
    await hid.connect()
    await hid.mouse_button(buttons=0x01)
    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt["type"] == CMD_MOUSE_BUTTON
    assert pkt["payload"] == bytes([0x01])
    await hid.disconnect()

@pytest.mark.asyncio
async def test_reset(pty_pair):
    master, slave = pty_pair
    path = os.ttyname(slave)
    hid = HIDBackend(uart_path=path, baud_rate=115200)
    await hid.connect()
    await hid.reset()
    data = os.read(master, 64)
    pkt = parse_packet(data)
    assert pkt["type"] == CMD_RESET
    await hid.disconnect()
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd software/kvmd && python -m pytest tests/test_hid.py -v`
Expected: FAIL — `kvmd.hid` not found

- [ ] **Step 3: Write HID backend**

```python
# software/kvmd/kvmd/hid.py
"""HID backend — sends keyboard/mouse commands to ESP32-S3 over UART."""
import asyncio
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'sim'))
from protocol import build_packet, CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON, CMD_MOUSE_SCROLL, CMD_RESET


class HIDBackend:
    def __init__(self, uart_path: str, baud_rate: int = 115200):
        self._uart_path = uart_path
        self._baud_rate = baud_rate
        self._fd: int | None = None

    async def connect(self):
        self._fd = os.open(self._uart_path, os.O_WRONLY | os.O_NOCTTY)

    async def disconnect(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def _send(self, cmd_type: int, payload: bytes = b""):
        if self._fd is None:
            raise RuntimeError("HID not connected")
        pkt = build_packet(cmd_type, payload)
        os.write(self._fd, pkt)

    async def key_press(self, keycode: int, modifier: int = 0):
        self._send(CMD_KEY_DOWN, bytes([modifier, keycode]))

    async def key_release(self, keycode: int, modifier: int = 0):
        self._send(CMD_KEY_UP, bytes([modifier, keycode]))

    async def mouse_move(self, dx: int, dy: int):
        self._send(CMD_MOUSE_MOVE, struct.pack("<hh", dx, dy))

    async def mouse_button(self, buttons: int):
        self._send(CMD_MOUSE_BUTTON, bytes([buttons]))

    async def mouse_scroll(self, delta: int):
        self._send(CMD_MOUSE_SCROLL, struct.pack("<b", delta))

    # NOTE: absolute mouse not implemented yet — needs CMD_MOUSE_ABS
    # added to protocol.py when ESP32 firmware supports it

    async def reset(self):
        self._send(CMD_RESET)
```

- [ ] **Step 4: Create __init__.py and requirements.txt**

```python
# software/kvmd/kvmd/__init__.py
```

```
# software/kvmd/requirements.txt
aiohttp>=3.9
pytest>=8.0
pytest-asyncio>=0.23
pytest-aiohttp>=1.0
```

Also create `software/kvmd/pyproject.toml`:
```toml
[tool.pytest.ini_options]
asyncio_mode = "auto"
```

- [ ] **Step 5: Run tests to verify they pass**

Run: `cd software/kvmd && pip install -r requirements.txt && python -m pytest tests/test_hid.py -v`
Expected: All 5 tests PASS

- [ ] **Step 6: Commit**

```bash
git add software/kvmd/
git commit -m "feat: add kvmd HID backend with UART protocol integration"
```

---

### Task 2: ATX Control Backend

**Files:**
- Create: `software/kvmd/kvmd/atx.py`
- Create: `software/kvmd/tests/test_atx.py`

- [ ] **Step 1: Write ATX backend tests**

```python
# software/kvmd/tests/test_atx.py
import pytest
from kvmd.atx import ATXBackend, MockATXBackend

@pytest.mark.asyncio
async def test_mock_power_on():
    atx = MockATXBackend()
    assert atx.power_led is False
    await atx.power_short_press()
    assert atx.power_pressed_count == 1

@pytest.mark.asyncio
async def test_mock_reset():
    atx = MockATXBackend()
    await atx.reset_press()
    assert atx.reset_pressed_count == 1

@pytest.mark.asyncio
async def test_mock_power_led():
    atx = MockATXBackend()
    atx.power_led = True
    state = await atx.get_state()
    assert state["power_led"] is True
    assert state["hdd_led"] is False

@pytest.mark.asyncio
async def test_mock_force_off():
    atx = MockATXBackend()
    await atx.power_long_press(duration=5.0)
    assert atx.power_long_pressed_count == 1
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd software/kvmd && python -m pytest tests/test_atx.py -v`
Expected: FAIL — `kvmd.atx` not found

- [ ] **Step 3: Write ATX backend**

```python
# software/kvmd/kvmd/atx.py
"""ATX power control backend.

Hardware mode: drives GPIO pins via sysfs to toggle optocouplers.
Mock mode: simulates ATX state for testing without hardware.
"""
import asyncio


class ATXBackend:
    """Base class for ATX control — subclass for GPIO or mock."""

    async def power_short_press(self):
        raise NotImplementedError

    async def power_long_press(self, duration: float = 5.0):
        raise NotImplementedError

    async def reset_press(self):
        raise NotImplementedError

    async def get_state(self) -> dict:
        raise NotImplementedError


class MockATXBackend(ATXBackend):
    """Mock ATX for simulation/testing."""

    def __init__(self):
        self.power_led: bool = False
        self.hdd_led: bool = False
        self.power_pressed_count: int = 0
        self.power_long_pressed_count: int = 0
        self.reset_pressed_count: int = 0

    async def power_short_press(self):
        self.power_pressed_count += 1
        self.power_led = not self.power_led

    async def power_long_press(self, duration: float = 5.0):
        self.power_long_pressed_count += 1
        self.power_led = False

    async def reset_press(self):
        self.reset_pressed_count += 1

    async def get_state(self) -> dict:
        return {
            "power_led": self.power_led,
            "hdd_led": self.hdd_led,
        }


class GPIOATXBackend(ATXBackend):
    """Real ATX control via sysfs GPIO on Duo S."""

    def __init__(self, power_pin: int, reset_pin: int,
                 power_led_pin: int, hdd_led_pin: int):
        self._pins = {
            "power": power_pin,
            "reset": reset_pin,
            "power_led": power_led_pin,
            "hdd_led": hdd_led_pin,
        }

    async def _pulse_gpio(self, pin: int, duration: float = 0.2):
        gpio_path = f"/sys/class/gpio/gpio{pin}"
        with open(f"{gpio_path}/value", "w") as f:
            f.write("1")
        await asyncio.sleep(duration)
        with open(f"{gpio_path}/value", "w") as f:
            f.write("0")

    async def _read_gpio(self, pin: int) -> bool:
        gpio_path = f"/sys/class/gpio/gpio{pin}"
        with open(f"{gpio_path}/value", "r") as f:
            return f.read().strip() == "1"

    async def power_short_press(self):
        await self._pulse_gpio(self._pins["power"], 0.2)

    async def power_long_press(self, duration: float = 5.0):
        await self._pulse_gpio(self._pins["power"], duration)

    async def reset_press(self):
        await self._pulse_gpio(self._pins["reset"], 0.2)

    async def get_state(self) -> dict:
        return {
            "power_led": await self._read_gpio(self._pins["power_led"]),
            "hdd_led": await self._read_gpio(self._pins["hdd_led"]),
        }
```

- [ ] **Step 4: Run tests**

Run: `cd software/kvmd && python -m pytest tests/test_atx.py -v`
Expected: All 4 tests PASS

- [ ] **Step 5: Commit**

```bash
git add software/kvmd/kvmd/atx.py software/kvmd/tests/test_atx.py
git commit -m "feat: add ATX control backend (mock + GPIO)"
```

---

### Task 3: Web Server + WebSocket Handler

**Files:**
- Create: `software/kvmd/kvmd/server.py`
- Create: `software/kvmd/tests/test_server.py`
- Create: `software/kvmd/web/index.html`
- Create: `software/kvmd/web/static/kvm.js`
- Create: `software/kvmd/web/static/kvm.css`

- [ ] **Step 1: Write server tests**

```python
# software/kvmd/tests/test_server.py
import os
import sys
import pytest
from aiohttp import web
from aiohttp.test_utils import AioHTTPTestCase, unittest_run_loop

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from kvmd.server import create_app
from kvmd.hid import HIDBackend
from kvmd.atx import MockATXBackend

@pytest.fixture
def pty_pair():
    master, slave = os.openpty()
    yield master, slave
    os.close(master)
    os.close(slave)

@pytest.mark.asyncio
async def test_index_page(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)
    resp = await client.get("/")
    assert resp.status == 200
    text = await resp.text()
    assert "KVM" in text
    await hid.disconnect()

@pytest.mark.asyncio
async def test_websocket_key_press(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)
    ws = await client.ws_connect("/ws")
    await ws.send_json({"type": "key", "keycode": 0x04, "modifier": 0, "state": True})
    data = os.read(master, 64)
    assert len(data) > 0
    await ws.close()
    await hid.disconnect()

@pytest.mark.asyncio
async def test_atx_state_endpoint(pty_pair, aiohttp_client):
    master, slave = pty_pair
    hid = HIDBackend(uart_path=os.ttyname(slave))
    await hid.connect()
    atx = MockATXBackend()
    atx.power_led = True
    app = create_app(hid=hid, atx=atx)
    client = await aiohttp_client(app)
    resp = await client.get("/api/atx")
    assert resp.status == 200
    data = await resp.json()
    assert data["power_led"] is True
    await hid.disconnect()
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd software/kvmd && python -m pytest tests/test_server.py -v`
Expected: FAIL — `kvmd.server` not found

- [ ] **Step 3: Write server module**

```python
# software/kvmd/kvmd/server.py
"""KVM web server — aiohttp app with WebSocket HID + REST ATX API."""
import json
import logging
import os
from pathlib import Path

from aiohttp import web

log = logging.getLogger("kvmd.server")

WEB_DIR = Path(__file__).parent.parent / "web"


async def _ws_handler(request):
    hid = request.app["hid"]
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    log.info("WebSocket client connected")

    async for msg in ws:
        if msg.type == web.WSMsgType.TEXT:
            try:
                data = json.loads(msg.data)
                t = data.get("type")
                if t == "key":
                    keycode = int(data.get("keycode", 0))
                    modifier = int(data.get("modifier", 0))
                    if data.get("state", True):
                        await hid.key_press(keycode=keycode, modifier=modifier)
                    else:
                        await hid.key_release(keycode=keycode, modifier=modifier)
                elif t == "mouse_move":
                    await hid.mouse_move(dx=int(data.get("dx", 0)), dy=int(data.get("dy", 0)))
                elif t == "mouse_button":
                    await hid.mouse_button(buttons=int(data.get("buttons", 0)))
                elif t == "mouse_scroll":
                    await hid.mouse_scroll(delta=int(data.get("delta", 0)))
                elif t == "reset":
                    await hid.reset()
                await ws.send_json({"ok": True})
            except Exception as e:
                log.error(f"WS error: {e}")
                await ws.send_json({"error": str(e)})

    log.info("WebSocket client disconnected")
    return ws


async def _atx_state(request):
    state = await request.app["atx"].get_state()
    return web.json_response(state)


async def _atx_power(request):
    await request.app["atx"].power_short_press()
    return web.json_response({"ok": True})


async def _atx_power_long(request):
    await request.app["atx"].power_long_press()
    return web.json_response({"ok": True})


async def _atx_reset(request):
    await request.app["atx"].reset_press()
    return web.json_response({"ok": True})


async def _index(request):
    return web.FileResponse(WEB_DIR / "index.html")


def create_app(hid, atx) -> web.Application:
    app = web.Application()
    app["hid"] = hid
    app["atx"] = atx
    app.router.add_get("/", _index)
    app.router.add_get("/ws", _ws_handler)
    app.router.add_get("/api/atx", _atx_state)
    app.router.add_post("/api/atx/power", _atx_power)
    app.router.add_post("/api/atx/power-long", _atx_power_long)
    app.router.add_post("/api/atx/reset", _atx_reset)
    app.router.add_static("/static", WEB_DIR / "static")
    return app
```

- [ ] **Step 4: Write web UI files**

Create `web/index.html` — KVM control page. Must contain "KVM" in the text (tests assert this). Include:
- Video placeholder div (for future uStreamer `<img>` tag)
- Mouse capture area (click to lock pointer, captures movement)
- ATX buttons: Power, Force Off, Reset
- WebSocket status indicator
- Inline `<script>` or link to `kvm.js`

Create `web/static/kvm.js`:
- Connect WebSocket to `ws://${location.host}/ws` with auto-reconnect
- `document.addEventListener("keydown"/"keyup")` → send `{"type":"key", ...}` when mouse is captured
- Pointer lock on click in capture area, `mousemove` → send `{"type":"mouse_move", ...}`
- `mousedown`/`mouseup` → `{"type":"mouse_button", ...}`
- `wheel` → `{"type":"mouse_scroll", ...}`
- ATX buttons call `fetch("/api/atx/power", {method:"POST"})` etc.
- Poll `/api/atx` every 2s for LED state updates

Create `web/static/kvm.css` — dark theme (background `#1a1a2e`, text `#e0e0e0`, accent `#00d4ff`)

- [ ] **Step 5: Run tests**

Run: `cd software/kvmd && python -m pytest tests/test_server.py -v`
Expected: All 3 tests PASS

- [ ] **Step 6: Commit**

```bash
git add software/kvmd/kvmd/server.py software/kvmd/tests/test_server.py software/kvmd/web/
git commit -m "feat: add kvmd web server with WebSocket HID + ATX API"
```

---

### Task 4: Entry Point + Simulation Runner

**Files:**
- Create: `software/kvmd/run.py`
- Modify: `mise.toml` — add `kvmd` and `kvmd:sim` tasks

- [ ] **Step 1: Write run.py**

```python
#!/usr/bin/env python3
"""KVM Daemon entry point."""
import argparse
import asyncio
import logging
from aiohttp import web

from kvmd.hid import HIDBackend
from kvmd.atx import MockATXBackend
from kvmd.server import create_app

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(name)s] %(message)s")
log = logging.getLogger("kvmd")


def main():
    parser = argparse.ArgumentParser(description="KVM Daemon")
    parser.add_argument("--uart", required=True, help="UART device path to ESP32-S3")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port")
    parser.add_argument("--host", default="0.0.0.0", help="Listen address")
    args = parser.parse_args()

    hid = HIDBackend(uart_path=args.uart, baud_rate=args.baud)
    # GPIOATXBackend will be wired in when running on Duo S hardware
    atx = MockATXBackend()

    async def start():
        await hid.connect()
        log.info(f"HID connected: {args.uart}")
        app = create_app(hid=hid, atx=atx)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, args.host, args.port)
        await site.start()
        log.info(f"KVM daemon running on http://{args.host}:{args.port}")
        await asyncio.Event().wait()

    try:
        asyncio.run(start())
    except KeyboardInterrupt:
        log.info("Stopped.")


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Add mise tasks**

Add to `mise.toml`:

```toml
[tasks."kvmd:sim"]
description = "Run kvmd in simulation mode (socat + hid_sim)"
run = """
#!/usr/bin/env bash
set -euo pipefail

SIM_DIR="{{config_root}}/software/sim"
KVMD_DIR="{{config_root}}/software/kvmd"

echo "Starting KVM daemon in simulation mode..."

# Create virtual serial pair
socat -d -d pty,raw,echo=0,link="$SIM_DIR/uart-kvmd" pty,raw,echo=0,link="$SIM_DIR/uart-esp32" &
SOCAT_PID=$!
sleep 1

# Start HID simulator on ESP32 side
python3 "$SIM_DIR/hid_sim.py" --uart "$SIM_DIR/uart-esp32" &
HID_PID=$!

# Start kvmd on KVMD side
python3 "$KVMD_DIR/run.py" --uart "$SIM_DIR/uart-kvmd" --mock-atx --port 8080 &
KVMD_PID=$!

echo ""
echo "KVM daemon: http://localhost:8080"
echo "HID sim: PID $HID_PID"
echo "Press Ctrl+C to stop."

trap "kill $SOCAT_PID $HID_PID $KVMD_PID 2>/dev/null; exit" INT TERM
wait
"""
```

- [ ] **Step 3: Test simulation mode**

Run: `mise run kvmd:sim`
Expected:
- socat creates virtual serial pair
- hid_sim.py starts
- kvmd starts on port 8080
- Open http://localhost:8080, type on keyboard → HID reports logged by hid_sim

- [ ] **Step 4: Commit**

```bash
git add software/kvmd/run.py mise.toml
git commit -m "feat: add kvmd entry point and simulation runner"
```

---

### Task 5: End-to-End Integration Test

**Files:**
- Create: `software/kvmd/tests/test_e2e.py`

- [ ] **Step 1: Write E2E test**

Test that starts kvmd with a pty pair, connects via aiohttp WebSocket, sends a key press, and verifies the HID protocol packet appears on the other end of the pty.

```python
# software/kvmd/tests/test_e2e.py
import os
import struct
import sys
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'sim'))
from protocol import parse_packet, CMD_KEY_DOWN, CMD_MOUSE_MOVE

from kvmd.hid import HIDBackend
from kvmd.atx import MockATXBackend
from kvmd.server import create_app

@pytest.fixture
def pty_pair():
    master, slave = os.openpty()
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
```

- [ ] **Step 2: Run all kvmd tests**

Run: `cd software/kvmd && python -m pytest tests/ -v`
Expected: All tests pass (HID + ATX + server + E2E)

- [ ] **Step 3: Commit**

```bash
git add software/kvmd/tests/test_e2e.py
git commit -m "test: add end-to-end WebSocket → UART → HID integration tests"
```

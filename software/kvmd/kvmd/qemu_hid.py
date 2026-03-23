"""QEMU QMP-based HID backend.

Injects keyboard and mouse events into a QEMU VM via the QMP
(QEMU Monitor Protocol) `input-send-event` command. Replaces the
UART-based HID backend when running in VM simulation mode.
"""
import asyncio
import json
import logging

log = logging.getLogger("kvmd.qemu_hid")

# USB HID keycode → QEMU qcode mapping (common keys)
# Full list: https://github.com/qemu/qemu/blob/master/ui/input-keymap-usb-to-qcode.c
_HID_TO_QCODE = {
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
    0x46: "print", 0x47: "scroll_lock", 0x48: "pause",
    0x49: "insert", 0x4A: "home", 0x4B: "pgup", 0x4C: "delete",
    0x4D: "end", 0x4E: "pgdn", 0x4F: "right", 0x50: "left",
    0x51: "down", 0x52: "up",
}

_MOD_QCODES = {
    0x01: "ctrl",       # L_CTRL
    0x02: "shift",      # L_SHIFT
    0x04: "alt",        # L_ALT
    0x08: "meta_l",     # L_GUI
    0x10: "ctrl_r",     # R_CTRL
    0x20: "shift_r",    # R_SHIFT
    0x40: "alt_r",      # R_ALT
    0x80: "meta_r",     # R_GUI
}

# QEMU mouse button mapping
_MOUSE_BUTTONS = {
    0x01: 0,  # LEFT → QEMU button 0
    0x02: 1,  # RIGHT → QEMU button 1
    0x04: 2,  # MIDDLE → QEMU button 2
}


class QMPConnection:
    """Async QMP client — connects to QEMU's QMP unix socket."""

    def __init__(self, socket_path: str):
        self._path = socket_path
        self._reader: asyncio.StreamReader | None = None
        self._writer: asyncio.StreamWriter | None = None
        self._lock = asyncio.Lock()

    async def connect(self):
        self._reader, self._writer = await asyncio.open_unix_connection(self._path)
        # Read QMP greeting
        greeting = await self._reader.readline()
        log.debug(f"QMP greeting: {greeting.decode().strip()}")
        # Send qmp_capabilities to enter command mode
        await self._execute({"execute": "qmp_capabilities"})
        log.info(f"QMP connected: {self._path}")

    async def disconnect(self):
        if self._writer:
            self._writer.close()
            await self._writer.wait_closed()

    async def _execute(self, cmd: dict) -> dict:
        async with self._lock:
            data = json.dumps(cmd).encode() + b"\n"
            self._writer.write(data)
            await self._writer.drain()
            while True:
                try:
                    line = await asyncio.wait_for(self._reader.readline(), timeout=5.0)
                except asyncio.TimeoutError:
                    log.error(f"QMP timeout waiting for response to: {cmd.get('execute')}")
                    return {"error": "timeout"}
                if not line:
                    log.error("QMP connection closed")
                    return {"error": "connection closed"}
                resp = json.loads(line)
                if "return" in resp or "error" in resp:
                    if "error" in resp:
                        log.error(f"QMP error: {resp['error']}")
                    return resp
                # Skip events (e.g. STOP, RESUME, etc.)
                log.debug(f"QMP event (skipped): {resp.get('event', 'unknown')}")

    async def input_send_event(self, events: list[dict]):
        resp = await self._execute({
            "execute": "input-send-event",
            "arguments": {"events": events},
        })


class QemuHIDBackend:
    """HID backend that injects events into QEMU via QMP.

    Same interface as HIDBackend so it's a drop-in replacement.
    """

    def __init__(self, qmp_socket: str):
        self._qmp = QMPConnection(qmp_socket)
        self._pressed_buttons: int = 0

    async def connect(self):
        await self._qmp.connect()

    async def disconnect(self):
        await self._qmp.disconnect()

    def _key_event(self, qcode: str, down: bool) -> dict:
        return {
            "type": "key",
            "data": {"down": down, "key": {"type": "qcode", "data": qcode}},
        }

    async def key_press(self, keycode: int, modifier: int = 0):
        events = []
        for bit, qcode in _MOD_QCODES.items():
            if modifier & bit:
                events.append(self._key_event(qcode, True))
        qcode = _HID_TO_QCODE.get(keycode)
        if qcode:
            events.append(self._key_event(qcode, True))
        else:
            log.warning(f"No qcode mapping for HID keycode 0x{keycode:02X}")
        if events:
            log.info(f"Key press: {[e['data']['key']['data'] for e in events]}")
            await self._qmp.input_send_event(events)

    async def key_release(self, keycode: int, modifier: int = 0):
        events = []
        qcode = _HID_TO_QCODE.get(keycode)
        if qcode:
            events.append(self._key_event(qcode, False))
        for bit, qcode in _MOD_QCODES.items():
            if modifier & bit:
                events.append(self._key_event(qcode, False))
        if events:
            await self._qmp.input_send_event(events)

    async def mouse_move(self, dx: int, dy: int):
        events = [
            {"type": "rel", "data": {"axis": "x", "value": dx}},
            {"type": "rel", "data": {"axis": "y", "value": dy}},
        ]
        await self._qmp.input_send_event(events)

    async def mouse_button(self, buttons: int):
        events = []
        for mask, qemu_btn in _MOUSE_BUTTONS.items():
            pressed = bool(buttons & mask)
            was_pressed = bool(self._pressed_buttons & mask)
            if pressed != was_pressed:
                events.append({
                    "type": "btn",
                    "data": {"down": pressed, "button": f"mouse-{['left', 'right', 'middle'][qemu_btn]}"},
                })
        self._pressed_buttons = buttons
        if events:
            await self._qmp.input_send_event(events)

    async def mouse_scroll(self, delta: int):
        events = [
            {"type": "rel", "data": {"axis": "y", "value": delta * 120}},
        ]
        # Scroll uses the "wheel" type in QMP — but it's actually btn events
        # Use QEMU's wheel-down/wheel-up button press approach
        if delta < 0:
            for _ in range(abs(delta)):
                await self._qmp.input_send_event([
                    {"type": "btn", "data": {"down": True, "button": "wheel-down"}},
                    {"type": "btn", "data": {"down": False, "button": "wheel-down"}},
                ])
        elif delta > 0:
            for _ in range(delta):
                await self._qmp.input_send_event([
                    {"type": "btn", "data": {"down": True, "button": "wheel-up"}},
                    {"type": "btn", "data": {"down": False, "button": "wheel-up"}},
                ])

    async def reset(self):
        # Release all keys/buttons
        self._pressed_buttons = 0

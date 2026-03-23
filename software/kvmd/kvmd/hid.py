"""HID backend: sends keyboard/mouse commands to ESP32-S3 over UART."""
import os
import struct
import sys

# Import shared protocol from the sim directory
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "../../../sim"))
from protocol import (  # noqa: E402
    CMD_KEY_DOWN,
    CMD_KEY_UP,
    CMD_MOUSE_BUTTON,
    CMD_MOUSE_MOVE,
    CMD_MOUSE_SCROLL,
    CMD_RESET,
    build_packet,
)


class HIDBackend:
    """Sends HID commands to the ESP32-S3 over a UART device file."""

    def __init__(self, uart_path: str, baud_rate: int = 115200) -> None:
        self.uart_path = uart_path
        self.baud_rate = baud_rate
        self._fd: int | None = None

    async def connect(self) -> None:
        """Open the UART device for writing."""
        self._fd = os.open(self.uart_path, os.O_WRONLY | os.O_NOCTTY)

    async def disconnect(self) -> None:
        """Close the UART device file descriptor."""
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    async def _send(self, cmd_type: int, payload: bytes) -> None:
        """Build a protocol packet and write it to the UART fd."""
        if self._fd is None:
            raise RuntimeError("HIDBackend is not connected")
        packet = build_packet(cmd_type, payload)
        os.write(self._fd, packet)

    async def key_press(self, keycode: int, modifier: int = 0) -> None:
        """Send a key-down event."""
        await self._send(CMD_KEY_DOWN, bytes([modifier, keycode]))

    async def key_release(self, keycode: int, modifier: int = 0) -> None:
        """Send a key-up event."""
        await self._send(CMD_KEY_UP, bytes([modifier, keycode]))

    async def mouse_move(self, dx: int, dy: int) -> None:
        """Send a relative mouse-move event."""
        await self._send(CMD_MOUSE_MOVE, struct.pack("<hh", dx, dy))

    async def mouse_button(self, buttons: int) -> None:
        """Send a mouse-button state event."""
        await self._send(CMD_MOUSE_BUTTON, bytes([buttons]))

    async def mouse_scroll(self, delta: int) -> None:
        """Send a mouse-scroll event."""
        await self._send(CMD_MOUSE_SCROLL, struct.pack("<b", delta))

    async def reset(self) -> None:
        """Send a reset command with empty payload."""
        await self._send(CMD_RESET, b"")

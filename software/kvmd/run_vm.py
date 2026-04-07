#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "aiohttp>=3.9",
#     "asyncvnc>=1.3",
#     "pillow>=10.0",
# ]
# ///
"""KVM Daemon entry point — VM simulation mode.

Supports two HID backends:
  --uart PATH    Use UART protocol (same as hardware). Default for full sim.
  --qmp-socket   Use QMP directly (bypasses UART protocol, for quick testing).

Video always comes from VNC (QEMU's built-in VNC server).
"""
import argparse
import asyncio
import logging
from pathlib import Path
from aiohttp import web

from kvmd.server import create_app

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(name)s] %(message)s")
log = logging.getLogger("kvmd")


class TeeHIDBackend:
    """Sends HID commands through both UART (firmware) and QMP (target QEMU)."""

    def __init__(self, uart_backend, qmp_backend):
        self.uart = uart_backend
        self.qmp = qmp_backend

    async def connect(self):
        await self.uart.connect()
        await self.qmp.connect()

    async def disconnect(self):
        await self.uart.disconnect()
        await self.qmp.disconnect()

    async def key_press(self, keycode, modifier=0):
        await self.uart.key_press(keycode, modifier)
        await self.qmp.key_press(keycode, modifier)

    async def key_release(self, keycode, modifier=0):
        await self.uart.key_release(keycode, modifier)
        await self.qmp.key_release(keycode, modifier)

    async def mouse_move(self, dx, dy):
        await self.uart.mouse_move(dx, dy)
        await self.qmp.mouse_move(dx, dy)

    async def mouse_button(self, buttons):
        await self.uart.mouse_button(buttons)
        await self.qmp.mouse_button(buttons)

    async def mouse_scroll(self, delta):
        await self.uart.mouse_scroll(delta)
        await self.qmp.mouse_scroll(delta)

    async def reset(self):
        await self.uart.reset()
        await self.qmp.reset()


def main():
    parser = argparse.ArgumentParser(description="KVM Daemon (VM simulation mode)")
    parser.add_argument("--uart", help="UART device path (real protocol path)")
    parser.add_argument("--qmp-socket", help="QMP socket path for direct HID injection")
    parser.add_argument("--qmp", help="QMP socket path for ATX control (system_reset, etc.)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port")
    parser.add_argument("--host", default="0.0.0.0", help="Listen address")
    args = parser.parse_args()

    if not args.uart and not args.qmp_socket:
        parser.error("at least one of --uart or --qmp-socket is required")

    # Select HID backend: UART, QMP, or tee (both)
    if args.uart and args.qmp_socket:
        # Tee mode: send HID through UART (for firmware + dashboard) AND QMP (for target QEMU)
        from kvmd.hid import HIDBackend
        from kvmd.qemu_hid import QemuHIDBackend
        uart_hid = HIDBackend(uart_path=args.uart)
        qmp_hid = QemuHIDBackend(qmp_socket=args.qmp_socket)
        hid = TeeHIDBackend(uart_hid, qmp_hid)
        hid_desc = f"Tee: UART({args.uart}) + QMP({args.qmp_socket})"
    elif args.uart:
        from kvmd.hid import HIDBackend
        hid = HIDBackend(uart_path=args.uart)
        hid_desc = f"UART: {args.uart}"
    else:
        from kvmd.qemu_hid import QemuHIDBackend
        hid = QemuHIDBackend(qmp_socket=args.qmp_socket)
        hid_desc = f"QMP: {args.qmp_socket}"

    # ATX backend: use QMP if --qmp provided, else mock
    qmp_for_atx = None
    if args.qmp:
        from kvmd.qemu_hid import QMPConnection
        from kvmd.atx import QemuATXBackend
        qmp_for_atx = QMPConnection(args.qmp)
        atx = QemuATXBackend(qmp_for_atx)
        log.info(f"ATX backend: QMP ({args.qmp})")
    else:
        from kvmd.atx import MockATXBackend
        atx = MockATXBackend()
        log.info("ATX backend: Mock (no --qmp provided)")

    # Virtual media backend (shares QMP connection with ATX)
    media = None
    if qmp_for_atx:
        from kvmd.media import QemuMediaBackend
        media_dir = str(Path(args.qmp).parent / "media")
        media = QemuMediaBackend(qmp_for_atx, media_dir)
        log.info(f"Virtual media: {media_dir}")

    async def start():
        await hid.connect()
        log.info(f"HID backend: {hid_desc}")

        if qmp_for_atx:
            await qmp_for_atx.connect()
            log.info("ATX QMP connected")

        app = create_app(hid=hid, atx=atx, media=media)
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

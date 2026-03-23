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

from kvmd.video import VNCVideoCapture
from kvmd.server import create_app

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(name)s] %(message)s")
log = logging.getLogger("kvmd")


def main():
    parser = argparse.ArgumentParser(description="KVM Daemon (VM simulation mode)")
    hid_group = parser.add_mutually_exclusive_group(required=True)
    hid_group.add_argument("--uart", help="UART device path (real protocol path)")
    hid_group.add_argument("--qmp-socket", help="QMP socket path (direct injection, bypasses UART)")
    parser.add_argument("--qmp", help="QMP socket path for ATX control (system_reset, etc.)")
    parser.add_argument("--vnc-host", default="127.0.0.1", help="VNC server host")
    parser.add_argument("--vnc-port", type=int, default=5900, help="VNC server port")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port")
    parser.add_argument("--host", default="0.0.0.0", help="Listen address")
    parser.add_argument("--fps", type=int, default=15, help="Video capture FPS")
    args = parser.parse_args()

    # Select HID backend
    if args.uart:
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

    video = VNCVideoCapture(
        host=args.vnc_host,
        port=args.vnc_port,
        fps=args.fps,
    )

    async def start():
        await hid.connect()
        log.info(f"HID backend: {hid_desc}")

        if qmp_for_atx:
            await qmp_for_atx.connect()
            log.info("ATX QMP connected")

        await video.start()
        log.info(f"VNC capture: {args.vnc_host}:{args.vnc_port}")

        app = create_app(hid=hid, atx=atx, video=video, media=media)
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

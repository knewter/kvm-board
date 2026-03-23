#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "aiohttp>=3.9",
# ]
# ///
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

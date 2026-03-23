"""VNC framebuffer capture → MJPEG stream.

Connects to a VNC server (e.g., QEMU's built-in VNC), captures
framebuffer updates, encodes as JPEG, and serves as an MJPEG
HTTP stream for the browser video element.
"""
import asyncio
import io
import logging
import time

log = logging.getLogger("kvmd.video")

try:
    import asyncvnc
    HAS_ASYNCVNC = True
except ImportError:
    HAS_ASYNCVNC = False

try:
    from PIL import Image
    HAS_PIL = True
except ImportError:
    HAS_PIL = False


class VNCVideoCapture:
    """Captures VNC framebuffer and provides JPEG frames."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5900,
                 fps: int = 15, quality: int = 80):
        self._host = host
        self._port = port
        self._fps = fps
        self._quality = quality
        self._frame: bytes | None = None
        self._frame_event = asyncio.Event()
        self._running = False
        self._task: asyncio.Task | None = None

    @property
    def has_frame(self) -> bool:
        return self._frame is not None

    @property
    def latest_frame(self) -> bytes | None:
        return self._frame

    async def start(self):
        if not HAS_ASYNCVNC:
            log.warning("asyncvnc not installed — video capture disabled")
            return
        if not HAS_PIL:
            log.warning("Pillow not installed — video capture disabled")
            return
        self._running = True
        self._task = asyncio.create_task(self._capture_loop())
        log.info(f"VNC capture started: {self._host}:{self._port}")

    async def stop(self):
        self._running = False
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass

    async def _capture_loop(self):
        interval = 1.0 / self._fps
        while self._running:
            try:
                async with asyncvnc.connect(self._host, self._port) as client:
                    last_w, last_h = client.video.width, client.video.height
                    log.info(f"VNC connected: {last_w}x{last_h}")
                    while self._running:
                        t0 = time.monotonic()
                        # screenshot() handles refresh + read loop internally
                        screen = await asyncio.wait_for(
                            client.screenshot(), timeout=2.0
                        )
                        if screen is not None:
                            h, w = screen.shape[:2]
                            if w != last_w or h != last_h:
                                log.info(f"VNC resolution changed: {last_w}x{last_h} → {w}x{h}, reconnecting")
                                self._frame = None  # clear stale frame
                                break  # reconnect to get new framebuffer size

                            img = Image.fromarray(screen, "RGBA").convert("RGB")
                            buf = io.BytesIO()
                            img.save(buf, format="JPEG", quality=self._quality)
                            self._frame = buf.getvalue()
                            self._frame_event.set()

                        elapsed = time.monotonic() - t0
                        if elapsed < interval:
                            await asyncio.sleep(interval - elapsed)

            except (ConnectionRefusedError, OSError) as e:
                log.warning(f"VNC connection failed: {e} — retrying in 2s")
                await asyncio.sleep(2)
            except Exception as e:
                log.error(f"VNC capture error: {e}")
                await asyncio.sleep(2)

    async def mjpeg_stream(self):
        """Async generator yielding MJPEG frames for HTTP streaming."""
        interval = 1.0 / self._fps
        while True:
            if self._frame:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(self._frame)).encode() + b"\r\n"
                    b"\r\n" + self._frame + b"\r\n"
                )
            await asyncio.sleep(interval)


class MockVideoCapture:
    """Mock video capture for testing without VNC."""

    def __init__(self):
        self._frame = None

    @property
    def has_frame(self) -> bool:
        return False

    @property
    def latest_frame(self) -> bytes | None:
        return None

    async def start(self):
        log.info("Mock video capture — no video stream")

    async def stop(self):
        pass

    async def mjpeg_stream(self):
        while True:
            await asyncio.sleep(1)
            yield b""

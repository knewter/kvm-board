"""aiohttp web server + WebSocket handler for the KVM daemon."""
import json
import logging
from pathlib import Path

from aiohttp import web

log = logging.getLogger("kvmd.server")
DIST_DIR = Path(__file__).parent.parent / "web" / "dist"
LEGACY_WEB_DIR = Path(__file__).parent.parent / "web"


async def _ws_handler(request):
    hid = request.app["hid"]
    ws = web.WebSocketResponse()
    await ws.prepare(request)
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
                log.exception("WebSocket handler error")
                await ws.send_json({"error": str(e)})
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
    web_dir = request.app["web_dir"]
    return web.FileResponse(web_dir / "index.html")


async def _video_stream(request):
    """MJPEG stream from VNC capture."""
    video = request.app.get("video")
    if not video or not video.has_frame:
        return web.Response(text="No video available", status=503)

    response = web.StreamResponse(
        status=200,
        headers={"Content-Type": "multipart/x-mixed-replace; boundary=frame"},
    )
    await response.prepare(request)
    try:
        async for chunk in video.mjpeg_stream():
            if chunk:
                await response.write(chunk)
    except (ConnectionResetError, ConnectionError):
        pass  # Client disconnected — normal for MJPEG streams
    return response


async def _video_snapshot(request):
    """Single JPEG frame."""
    video = request.app.get("video")
    if not video or not video.latest_frame:
        return web.Response(text="No video available", status=503)
    return web.Response(body=video.latest_frame, content_type="image/jpeg")


def create_app(hid, atx, video=None) -> web.Application:
    """Create and return the aiohttp Application with all routes configured."""
    app = web.Application()
    app["hid"] = hid
    app["atx"] = atx
    if video:
        app["video"] = video

    # Serve from Astro dist/ if built, otherwise fall back to legacy web/
    if DIST_DIR.exists() and (DIST_DIR / "index.html").exists():
        web_dir = DIST_DIR
    else:
        web_dir = LEGACY_WEB_DIR
    app["web_dir"] = web_dir

    app.router.add_get("/ws", _ws_handler)
    app.router.add_get("/api/atx", _atx_state)
    app.router.add_post("/api/atx/power", _atx_power)
    app.router.add_post("/api/atx/power-long", _atx_power_long)
    app.router.add_post("/api/atx/reset", _atx_reset)
    app.router.add_get("/api/video/stream", _video_stream)
    app.router.add_get("/api/video/snapshot", _video_snapshot)
    app.router.add_get("/", _index)
    # Catch-all static — must be last. Serves _astro/ (dist) or static/ (legacy)
    app.router.add_static("/", web_dir)
    return app

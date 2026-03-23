"""aiohttp web server + WebSocket handler for the KVM daemon."""
import json
import logging
import os
from pathlib import Path

import aiohttp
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



async def _media_list(request):
    """List available ISO files."""
    media = request.app.get("media")
    if not media:
        return web.json_response({"isos": [], "mounted": None})
    return web.json_response(await media.list_media())


async def _media_upload(request):
    """Upload an ISO file."""
    media = request.app.get("media")
    if not media:
        return web.json_response({"error": "virtual media not available"}, status=501)
    reader = await request.multipart()
    field = await reader.next()
    if not field or field.name != "file":
        return web.json_response({"error": "no file field"}, status=400)
    filename = field.filename or "upload.iso"
    result = await media.upload(filename, field)
    return web.json_response(result)


async def _media_mount(request):
    """Mount an ISO by filename."""
    media = request.app.get("media")
    if not media:
        return web.json_response({"error": "virtual media not available"}, status=501)
    data = await request.json()
    filename = data.get("filename")
    if not filename:
        return web.json_response({"error": "filename required"}, status=400)
    result = await media.mount(filename)
    return web.json_response(result)


async def _media_download(request):
    """Download an ISO from a URL."""
    media = request.app.get("media")
    if not media:
        return web.json_response({"error": "virtual media not available"}, status=501)
    data = await request.json()
    url = data.get("url")
    filename = data.get("filename")
    if not url or not filename:
        return web.json_response({"error": "url and filename required"}, status=400)
    result = await media.download(url, filename)
    return web.json_response(result)


async def _media_eject(request):
    """Eject (unmount) current media."""
    media = request.app.get("media")
    if not media:
        return web.json_response({"error": "virtual media not available"}, status=501)
    result = await media.eject()
    return web.json_response(result)


GO2RTC_URL = os.environ.get("GO2RTC_URL", "http://127.0.0.1:1984")


async def _rtc_proxy(request):
    """Reverse proxy /rtc/* to go2rtc."""
    path = request.match_info.get("path", "")
    target = f"{GO2RTC_URL}/{path}"
    if request.query_string:
        target += f"?{request.query_string}"

    async with aiohttp.ClientSession() as session:
        try:
            async with session.request(
                method=request.method,
                url=target,
                headers={k: v for k, v in request.headers.items()
                         if k.lower() not in ("host", "content-length")},
                data=await request.read(),
            ) as resp:
                body = await resp.read()
                return web.Response(
                    body=body,
                    status=resp.status,
                    content_type=resp.content_type,
                )
        except aiohttp.ClientError as e:
            return web.json_response({"error": f"go2rtc unreachable: {e}"}, status=502)


def create_app(hid, atx, media=None) -> web.Application:
    """Create and return the aiohttp Application with all routes configured."""
    app = web.Application()
    app["hid"] = hid
    app["atx"] = atx
    if media:
        app["media"] = media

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
    app.router.add_get("/api/media", _media_list)
    app.router.add_post("/api/media/upload", _media_upload)
    app.router.add_post("/api/media/mount", _media_mount)
    app.router.add_post("/api/media/download", _media_download)
    app.router.add_post("/api/media/eject", _media_eject)
    # Reverse proxy /rtc/* to go2rtc (WebRTC signaling)
    app.router.add_route("*", "/rtc/{path:.*}", _rtc_proxy)
    app.router.add_get("/", _index)
    # Catch-all static — must be last. Serves _astro/ (dist) or static/ (legacy)
    app.router.add_static("/", web_dir)
    return app

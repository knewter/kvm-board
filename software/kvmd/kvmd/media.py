"""Virtual media backend: ISO upload, mount, eject via QEMU QMP."""
import logging
import os
from pathlib import Path

log = logging.getLogger("kvmd.media")


class QemuMediaBackend:
    """Virtual CD-ROM drive controlled via QMP blockdev-change-medium."""

    def __init__(self, qmp, media_dir: str):
        self._qmp = qmp
        self._media_dir = Path(media_dir)
        self._media_dir.mkdir(parents=True, exist_ok=True)
        self._mounted: str | None = None

    async def list_media(self) -> dict:
        isos = sorted(
            f.name for f in self._media_dir.iterdir()
            if f.suffix.lower() in (".iso", ".img")
        )
        return {"isos": isos, "mounted": self._mounted}

    async def upload(self, filename: str, field) -> dict:
        # Sanitize filename
        safe_name = Path(filename).name
        dest = self._media_dir / safe_name
        size = 0
        with open(dest, "wb") as f:
            while True:
                chunk = await field.read_chunk(8192)
                if not chunk:
                    break
                f.write(chunk)
                size += len(chunk)
        log.info(f"Uploaded: {safe_name} ({size} bytes)")
        return {"ok": True, "filename": safe_name, "size": size}

    async def mount(self, filename: str) -> dict:
        safe_name = Path(filename).name
        path = self._media_dir / safe_name
        if not path.exists():
            return {"error": f"file not found: {safe_name}"}

        resp = await self._qmp._execute({
            "execute": "blockdev-change-medium",
            "arguments": {
                "device": "ide0-cd0",
                "filename": str(path.resolve()),
            },
        })
        if "error" in resp:
            return {"error": resp["error"]}
        self._mounted = safe_name
        log.info(f"Mounted: {safe_name}")
        return {"ok": True, "mounted": safe_name}

    async def eject(self) -> dict:
        resp = await self._qmp._execute({
            "execute": "eject",
            "arguments": {"device": "ide0-cd0"},
        })
        if "error" in resp:
            return {"error": resp["error"]}
        prev = self._mounted
        self._mounted = None
        log.info(f"Ejected: {prev}")
        return {"ok": True}

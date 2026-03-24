"""Virtual media backend: ISO upload, download, mount, eject via QEMU QMP."""
import asyncio
import logging
import os
import subprocess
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

    async def download(self, url: str, filename: str) -> dict:
        """Download an ISO from a URL using curl."""
        safe_name = Path(filename).name
        dest = self._media_dir / safe_name
        if dest.exists():
            log.info(f"Already downloaded: {safe_name}")
            return {"ok": True, "filename": safe_name, "cached": True}
        log.info(f"Downloading: {url} → {safe_name}")
        try:
            proc = await asyncio.create_subprocess_exec(
                "curl", "-L", "--progress-bar", "-o", str(dest), url,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE,
            )
            _, stderr = await proc.communicate()
            if proc.returncode != 0:
                dest.unlink(missing_ok=True)
                return {"error": f"download failed: {stderr.decode().strip()}"}
            size = dest.stat().st_size
            log.info(f"Downloaded: {safe_name} ({size} bytes)")
            return {"ok": True, "filename": safe_name, "size": size}
        except Exception as e:
            dest.unlink(missing_ok=True)
            return {"error": str(e)}

    async def mount(self, filename: str) -> dict:
        safe_name = Path(filename).name
        path = self._media_dir / safe_name
        if not path.exists():
            return {"error": f"file not found: {safe_name}"}

        # Eject current media first (ignore errors — might already be empty)
        await self._qmp._execute({
            "execute": "eject",
            "arguments": {"device": "cdrom0", "force": True},
        })

        resp = await self._qmp._execute({
            "execute": "blockdev-change-medium",
            "arguments": {
                "device": "cdrom0",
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
            "arguments": {"device": "cdrom0"},
        })
        if "error" in resp:
            return {"error": resp["error"]}
        prev = self._mounted
        self._mounted = None
        log.info(f"Ejected: {prev}")
        return {"ok": True}

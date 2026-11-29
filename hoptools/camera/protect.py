"""UniFi Protect Integration API client for the test-area camera ("Project Camera").

Read-only by default. Configuration (environment wins over files):

* ``HOP_PROTECT_HOST``  console address, default ``192.168.1.1``.
* ``HOP_PROTECT_API_KEY``  API key; else the file named by
  ``HOP_PROTECT_API_KEY_FILE``; else ``.secrets/protect_api_key`` in this
  checkout or any parent directory (so linked worktrees under
  ``<Project>/worktrees/`` find the project root's key without copying it).
* ``HOP_CAMERA_NAME``  camera name, default ``Project Camera``. The tools
  deliberately operate on this one camera only.

The API key and RTSPS stream URLs (which embed an access token) are secrets:
they are never printed, logged or written to recordings. The console uses a
self-signed certificate, so TLS is encrypted but not verified (LAN only).
"""
from __future__ import annotations

import json
import os
import re
import ssl
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_HOST = "192.168.1.1"
DEFAULT_CAMERA = "Project Camera"
KEY_RELATIVE = Path(".secrets") / "protect_api_key"
QUALITIES = ("high", "medium", "low", "package")
_URL_RE = re.compile(r"rtsps?://\S+")


class CameraError(RuntimeError):
    """Protect API, stream or media failure (messages never contain secrets)."""


def redact(text: str) -> str:
    """Removes stream URLs (which carry access tokens) from text meant for people."""
    return _URL_RE.sub("rtsps://<redacted>", text)


def key_file_candidates(start: Path | None = None) -> list[Path]:
    start = (start or ROOT).resolve()
    return [p / KEY_RELATIVE for p in (start, *start.parents)]


def api_key(start: Path | None = None) -> str:
    """$HOP_PROTECT_API_KEY, $HOP_PROTECT_API_KEY_FILE, else .secrets/protect_api_key upward from the checkout."""
    value = os.environ.get("HOP_PROTECT_API_KEY", "").strip()
    if value:
        return value
    named = os.environ.get("HOP_PROTECT_API_KEY_FILE")
    candidates = [Path(named).expanduser()] if named else key_file_candidates(start)
    for path in candidates:
        if path.is_file():
            value = path.read_text().strip()
            if value:
                return value
    raise CameraError("no UniFi Protect API key: set HOP_PROTECT_API_KEY or create .secrets/protect_api_key "
                      "in the project root (see docs/CAMERA.md)")


@dataclass
class CameraInfo:
    id: str
    name: str
    type: str
    state: str
    osd_date: bool
    raw: dict[str, Any]

    @classmethod
    def from_api(cls, d: dict[str, Any]) -> "CameraInfo":
        return cls(id=d.get("id", ""), name=d.get("name", ""), type=d.get("type", ""), state=d.get("state", ""),
                   osd_date=bool((d.get("osdSettings") or {}).get("isDateEnabled")), raw=d)


class ProtectClient:
    """Minimal Protect Integration API (``/proxy/protect/integration/v1``) client."""

    def __init__(self, host: str | None = None, key: str | None = None, *, timeout: float = 15.0,
                 base_url: str | None = None):
        self.host = host or os.environ.get("HOP_PROTECT_HOST", DEFAULT_HOST)
        self.base_url = (base_url or f"https://{self.host}/proxy/protect/integration/v1").rstrip("/")
        self._key = key
        self.timeout = timeout
        self._ssl = ssl.create_default_context()
        self._ssl.check_hostname = False          # self-signed console certificate (CN=unifi.local)
        self._ssl.verify_mode = ssl.CERT_NONE

    @property
    def key(self) -> str:
        if self._key is None:
            self._key = api_key()
        return self._key

    def request(self, method: str, path: str, *, query: dict[str, Any] | None = None, body: Any = None,
                accept: str = "application/json") -> tuple[bytes, str]:
        url = f"{self.base_url}/{path.lstrip('/')}"
        if query:
            url += "?" + urllib.parse.urlencode(query)
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(url, data=data, method=method,
                                     headers={"X-API-KEY": self.key, "Accept": accept,
                                              **({"Content-Type": "application/json"} if data else {})})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout, context=self._ssl) as resp:
                return resp.read(), resp.headers.get("Content-Type", "")
        except urllib.error.HTTPError as exc:
            try:
                detail = exc.read()[:300].decode("utf-8", "replace")
            finally:
                exc.close()
            hint = " (API key rejected)" if exc.code in (401, 403) else ""
            raise CameraError(f"Protect {method} {path.split('?')[0]}: HTTP {exc.code}{hint}: {redact(detail)}") from None
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            reason = getattr(exc, "reason", exc)
            raise CameraError(f"cannot reach UniFi Protect at {self.host}: {reason}") from None

    def get_json(self, path: str, **kw: Any) -> Any:
        payload, _ = self.request("GET", path, **kw)
        return json.loads(payload)

    def version(self) -> str:
        return str(self.get_json("meta/info").get("applicationVersion", "?"))

    def find_camera(self, name: str | None = None) -> CameraInfo:
        wanted = name or os.environ.get("HOP_CAMERA_NAME", DEFAULT_CAMERA)
        for cam in self.get_json("cameras"):
            if cam.get("name") == wanted:
                return CameraInfo.from_api(cam)
        raise CameraError(f"camera {wanted!r} not found in UniFi Protect (set HOP_CAMERA_NAME if it was renamed)")

    def snapshot(self, camera_id: str, *, high_quality: bool = True) -> bytes:
        payload, ctype = self.request("GET", f"cameras/{camera_id}/snapshot",
                                      query={"highQuality": "true"} if high_quality else None, accept="image/jpeg")
        if not payload.startswith(b"\xff\xd8"):
            raise CameraError(f"snapshot was not a JPEG (content type {ctype!r}, {len(payload)} bytes)")
        return payload

    def stream_urls(self, camera_id: str) -> dict[str, str | None]:
        """RTSPS URLs per quality (None when that share is off). Secret: never print them."""
        return self.get_json(f"cameras/{camera_id}/rtsps-stream")

    def enable_streams(self, camera_id: str, qualities: list[str]) -> dict[str, str | None]:
        """Creates RTSPS shares. A persistent Protect configuration change: needs task authorization."""
        payload, _ = self.request("POST", f"cameras/{camera_id}/rtsps-stream", body={"qualities": qualities})
        return json.loads(payload)

    def disable_streams(self, camera_id: str, qualities: list[str]) -> None:
        """Removes RTSPS shares. A persistent Protect configuration change: needs task authorization."""
        self.request("DELETE", f"cameras/{camera_id}/rtsps-stream", query={"qualities": ",".join(qualities)})


class ProjectCamera:
    """The test-area camera: snapshots, recordings and status in one object.

        cam = ProjectCamera()
        cam.snapshot("output/camera/before.jpg", width=1280)
        with cam.record(label="stand-test") as rec:
            rec.note("stand_up sent")
    """

    def __init__(self, client: ProtectClient | None = None, name: str | None = None):
        self.client = client or ProtectClient()
        self._name = name
        self._info: CameraInfo | None = None

    @property
    def info(self) -> CameraInfo:
        if self._info is None:
            self._info = self.client.find_camera(self._name)
        return self._info

    def status(self) -> dict[str, Any]:
        info = self.client.find_camera(self._name)
        self._info = info
        shares = self.client.stream_urls(info.id)
        return dict(ok=True, protect_host=self.client.host, protect_version=self.client.version(),
                    camera=dict(name=info.name, id=info.id, type=info.type, state=info.state),
                    osd_date_enabled=info.osd_date,
                    stream_shares={q: bool(shares.get(q)) for q in QUALITIES if q in shares})

    def stream_url(self, quality: str = "medium") -> str:
        url = self.client.stream_urls(self.info.id).get(quality)
        if not url:
            raise CameraError(f"no RTSPS {quality!r} stream share on {self.info.name!r}; an authorized person can "
                              f"enable it: ./hop camera stream-share enable --qualities {quality}")
        return url

    def snapshot(self, path: Path | str | None = None, *, width: int | None = None,
                 high_quality: bool = True) -> dict[str, Any]:
        """Saves a JPEG (default output/camera/snapshots/<UTC>Z.jpg); returns path and host request times."""
        requested = time.time()
        data = self.client.snapshot(self.info.id, high_quality=high_quality)
        received = time.time()
        if path is None:
            stamp = time.strftime("%Y%m%dT%H%M%S", time.gmtime(received)) + f"{received % 1:.3f}"[1:].replace(".", "_")
            path = ROOT / "output" / "camera" / "snapshots" / f"{stamp}Z.jpg"
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        size = None
        if width:
            from .media import resize_jpeg
            data, size = resize_jpeg(data, width)
        path.write_bytes(data)
        if size is None:
            from .media import jpeg_size
            size = jpeg_size(data)
        return dict(ok=True, path=str(path), bytes=len(data), width=size[0], height=size[1],
                    requested_host_time=round(requested, 3), received_host_time=round(received, 3),
                    camera=self.info.name)

    def record(self, out_dir: Path | str | None = None, **kw: Any):
        """CameraRecorder context manager (see hoptools.camera.recorder)."""
        from .recorder import CameraRecorder
        return CameraRecorder(self, out_dir, **kw)

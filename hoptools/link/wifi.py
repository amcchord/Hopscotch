"""Wi-Fi helpers that share verification with the Bluetooth path.

The established Wi-Fi tooling stays in ``scripts/robot_wifi.py`` (its CLI and
tests are unchanged); this module imports it for `device_token`,
`application_identity`, `request` and `deploy`, and adds the raw saved-run
endpoint ``GET /api/log.bin``.

``/api/log.bin`` (Bearer token like ``/api/log``): 200 with
``application/octet-stream`` body = the raw BAL2 file plus ``X-Log-CRC32``
(8 lowercase hex) and ``X-Log-Size``; 409 when not disarmed or a log is being
saved; 429 if a download is already active; 404 if there is no saved run.
"""
from __future__ import annotations

import importlib.util
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from types import ModuleType
from typing import Any

from . import logfile
from .errors import LinkError, LogIntegrityError

ROOT = Path(__file__).resolve().parents[2]
ROBOT_WIFI = ROOT / "scripts" / "robot_wifi.py"
DEFAULT_HOST = "http://hopscotch.local"
_module: ModuleType | None = None


def load_robot_wifi() -> ModuleType:
    """Imports scripts/robot_wifi.py once (scripts/ is added to sys.path for its helpers)."""
    global _module
    if _module is None:
        existing = sys.modules.get("robot_wifi")
        if existing is not None and Path(getattr(existing, "__file__", "")).resolve() == ROBOT_WIFI:
            _module = existing
        else:
            scripts = str(ROBOT_WIFI.parent)
            if scripts not in sys.path:
                sys.path.insert(0, scripts)
            spec = importlib.util.spec_from_file_location("robot_wifi", ROBOT_WIFI)
            assert spec and spec.loader
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            sys.modules.setdefault("robot_wifi", module)
            _module = module
    return _module


def device_token(secrets_file: Path | None = None) -> str:
    """$HOPSCOTCH_API_TOKEN, else HOPSCOTCH_API_TOKEN from src/network_secrets.h (never printed)."""
    return load_robot_wifi().device_token(Path(secrets_file) if secrets_file else None)


class WifiLogError(LinkError):
    """The robot refused or failed a /api/log.bin download."""

    MESSAGES = {
        404: "no saved run on the robot",
        409: "robot must be disarmed and finished saving the log",
        429: "another log download is already active",
        401: "unauthorized (check HOPSCOTCH_API_TOKEN)",
    }

    def __init__(self, status: int, body: str = ""):
        self.status = status
        self.body = body
        text = self.MESSAGES.get(status, "download failed")
        super().__init__(f"GET /api/log.bin -> HTTP {status}: {text}" + (f" ({body.strip()[:120]})" if body.strip() else ""))


def fetch_log_bin(host: str, *, token: str | None = None, secrets_file: Path | None = None,
                  timeout: float = 120.0) -> tuple[bytes, dict[str, Any]]:
    """Downloads and verifies the raw saved run; returns (bytes, info). Writes nothing."""
    token = token or device_token(secrets_file)
    url = host.rstrip("/") + "/api/log.bin"
    req = urllib.request.Request(url, headers={"Authorization": "Bearer " + token,
                                               "Accept": "application/octet-stream"})
    started = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = resp.read()
            headers = resp.headers
    except urllib.error.HTTPError as exc:
        try:
            body = exc.read().decode("utf-8", "replace") if exc.fp else ""
        finally:
            exc.close()
        raise WifiLogError(exc.code, body) from None
    seconds = time.monotonic() - started
    size_header, crc_header = headers.get("X-Log-Size"), headers.get("X-Log-CRC32")
    try:
        expected_size = int(size_header) if size_header is not None else None
        expected_crc = int(crc_header, 16) if crc_header is not None else None
    except ValueError:
        raise LogIntegrityError(f"malformed X-Log-Size/X-Log-CRC32 headers ({size_header!r}, {crc_header!r})") from None
    if expected_size is None or expected_crc is None:
        raise LogIntegrityError("response lacks X-Log-Size / X-Log-CRC32; firmware too old for /api/log.bin?")
    summary = logfile.verify_bal(data, expected_size=expected_size, expected_crc=expected_crc)
    info = dict(summary.as_dict(), transport="wifi", seconds=round(seconds, 3),
                bytes_per_second=round(len(data) / seconds) if seconds > 0 else None)
    return data, info


def download_log_bin(host: str = DEFAULT_HOST, path: Path | None = None, *, token: str | None = None,
                     secrets_file: Path | None = None, timeout: float = 120.0,
                     directory: Path | None = None) -> Path:
    """GET /api/log.bin, verify size + CRC-32 + BAL2 checksum, save atomically as .bal.

    Never overwrites an existing file. Returns the saved path; `last_info`
    holds the verification summary of the most recent download.
    """
    global last_info
    data, info = fetch_log_bin(host, token=token, secrets_file=secrets_file, timeout=timeout)
    dest = logfile.save_bal(data, Path(path) if path else logfile.default_log_path("wifi", directory))
    last_info = dict(info, path=str(dest))
    return dest


last_info: dict[str, Any] = {}

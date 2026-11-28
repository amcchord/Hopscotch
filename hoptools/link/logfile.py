"""Verification and safe saving of raw BAL2 saved-run files.

Both download paths (Bluetooth `LogRead`, Wi-Fi ``GET /api/log.bin``) receive
the exact on-flash file and finish here, so they produce identical ``.bal``
files. Layout: src/balance_telemetry.h (`BalanceLogFileHeader`, 388 bytes in
schema 13, followed by `sample_count` samples; `checksum` is FNV-1a 32 over
the sample bytes).
"""
from __future__ import annotations

import os
import struct
import tempfile
import time
import zlib
from dataclasses import asdict, dataclass
from pathlib import Path

from .errors import LogIntegrityError

BAL2_MAGIC = 0x324C4142           # b"BAL2" little-endian
MIN_HEADER = 28                   # magic .. checksum
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_LOG_DIR = ROOT / "telemetry_logs"
BUNDLE_DIR = ROOT / "output" / "telemetry" / "runs"


def fnv1a32(data: bytes, value: int = 2166136261) -> int:
    for b in data:
        value = ((value ^ b) * 16777619) & 0xFFFFFFFF
    return value


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


@dataclass
class BalSummary:
    size: int
    crc32: int
    schema: int
    header_size: int
    sample_size: int
    features: int
    sample_count: int
    start_uptime_ms: int
    end_uptime_ms: int
    checksum: int
    checksum_verified: bool

    def as_dict(self) -> dict:
        d = asdict(self)
        d["crc32"] = f"{self.crc32:08x}"
        d["checksum"] = f"{self.checksum:08x}"
        return d


def verify_bal(data: bytes, *, expected_size: int | None = None, expected_crc: int | None = None) -> BalSummary:
    """Checks transport size/CRC-32 and the BAL2 header and FNV-1a sample checksum.

    Raises LogIntegrityError on any mismatch. The sample checksum is verified
    whenever the header describes a complete file (always, for a valid file).
    """
    if expected_size is not None and len(data) != expected_size:
        raise LogIntegrityError(f"size mismatch: received {len(data)} bytes, robot reported {expected_size}")
    actual_crc = crc32(data)
    if expected_crc is not None and actual_crc != expected_crc:
        raise LogIntegrityError(f"CRC-32 mismatch: computed {actual_crc:08x}, robot reported {expected_crc:08x}")
    if len(data) < MIN_HEADER:
        raise LogIntegrityError(f"file too short for a BAL2 header ({len(data)} bytes)")
    magic, schema, header_size, sample_size, features, count, start, end, checksum = struct.unpack_from(
        "<IHHHHIIII", data, 0)
    if magic != BAL2_MAGIC:
        raise LogIntegrityError(f"not a BAL2 file (magic {magic:08x})")
    if header_size < MIN_HEADER or sample_size == 0:
        raise LogIntegrityError(f"implausible BAL2 header (header {header_size}, sample {sample_size} bytes)")
    body_end = header_size + count * sample_size
    if body_end != len(data):
        raise LogIntegrityError(f"BAL2 header describes {body_end} bytes but file has {len(data)}")
    computed = fnv1a32(data[header_size:body_end])
    if computed != checksum:
        raise LogIntegrityError(f"BAL2 sample checksum mismatch: computed {computed:08x}, header {checksum:08x}")
    return BalSummary(len(data), actual_crc, schema, header_size, sample_size, features, count,
                      start, end, checksum, True)


def default_log_path(transport: str, directory: Path | None = None) -> Path:
    """telemetry_logs/bal_YYYYmmddTHHMMSSZ_<transport>.bal (UTC, like the newest captures).

    The trailing Z lets hoptools.telemetry date the run unambiguously. Adds -2,
    -3 ... rather than ever reusing an existing name.
    """
    base = (directory or DEFAULT_LOG_DIR) / time.strftime(f"bal_%Y%m%dT%H%M%SZ_{transport}", time.gmtime())
    candidate, n = base.with_suffix(".bal"), 1
    while candidate.exists():
        n += 1
        candidate = base.with_name(f"{base.name}-{n}.bal")
    return candidate


def save_bal(data: bytes, path: Path) -> Path:
    """Writes `data` to `path` atomically and never replaces an existing file.

    The bytes go to a temporary file in the same directory, are fsynced, then
    hard-linked into place (link fails if the name exists).
    """
    path = Path(path)
    if path.exists():
        raise FileExistsError(f"refusing to overwrite {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".partial", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        try:
            os.link(tmp, path)
        except FileExistsError:
            raise FileExistsError(f"refusing to overwrite {path}") from None
        except OSError:
            # Filesystems without hard links: exclusive create still never overwrites.
            with open(path, "xb") as f:
                f.write(data)
                f.flush()
                os.fsync(f.fileno())
    finally:
        try:
            os.unlink(tmp)
        except FileNotFoundError:
            pass
    return path


def bundle(path: Path) -> Path | None:
    """Converts a saved .bal into the standard run bundle via hoptools.telemetry, if installed.

    Returns the bundle path, or None when the telemetry package is unavailable.
    """
    try:
        from hoptools.telemetry.bundle import bundle_from_file  # type: ignore
    except ImportError:
        return None
    # Same place as `python -m hoptools.telemetry build-dataset --full`; the
    # committed telemetry/ dataset is regenerated from raw files instead.
    return Path(bundle_from_file(Path(path), BUNDLE_DIR))

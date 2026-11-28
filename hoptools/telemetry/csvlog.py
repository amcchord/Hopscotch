"""Reader for every text form of balance telemetry in the repository.

Handles the firmware CSV export (``dumpLog``; telemetry schemas 1-13) both as
the verbatim transfer (``.wire`` over Wi-Fi, ``.serial`` over USB, including
``[Balance] --- Log dump`` wrapper lines and the ``# transport_fnv1a`` trailer)
and as the cleaned ``.csv`` written by ``scripts/validate_telemetry.py``, plus
every historical pre-binary CSV layout listed in ``schema.LEGACY_LAYOUTS``.
"""
from __future__ import annotations

import hashlib
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

from . import schema
from .balfile import fnv1a32
from .model import Run, TelemetryError

DUMP_BEGIN = re.compile(rb"\[Balance\] --- Log dump \((\d+) bytes, (?:(\d+) samples|legacy schema)\) ---")
DUMP_END = b"[Balance] --- End of log ---"
CONFIG_MARKER = b"# === BALANCE CONFIG ==="
_COLUMN_NAME = re.compile(r"^[a-z][a-z0-9_]*$")
_INT = re.compile(r"^[+-]?\d+$")
_FLOAT = re.compile(r"^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$|^[+-]?(nan|inf)$", re.I)

PathOrText = Union[str, bytes, Path]


def _load(path_or_text: PathOrText) -> Tuple[bytes, Optional[str]]:
    if isinstance(path_or_text, Path):
        return path_or_text.read_bytes(), str(path_or_text)
    if isinstance(path_or_text, (bytes, bytearray)):
        return bytes(path_or_text), None
    if isinstance(path_or_text, str):
        if "\n" in path_or_text:
            return path_or_text.encode("utf-8"), None
        return Path(path_or_text).read_bytes(), path_or_text
    raise TypeError("read_csv_log expects a path, text or bytes")


def _typed(token: str) -> Any:
    if _INT.match(token):
        return int(token)
    if _FLOAT.match(token):
        return float(token)
    raise ValueError(token)


def _metadata_value(value: str) -> Any:
    if _INT.match(value):
        return int(value)
    if _FLOAT.match(value) and not value.lower().lstrip("+-") in ("nan", "inf"):
        return float(value)
    if value in ("true", "false"):
        return value == "true"
    return value


def split_metadata(metadata: Dict[str, str]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Split '# key=value' metadata into (controller config, loop profile) typed dicts."""
    config: Dict[str, Any] = {}
    profile: Dict[str, Any] = {}
    curve: Dict[int, List[float]] = {}
    for key, value in metadata.items():
        if key in schema.HEADER_METADATA_KEYS:
            continue
        if key.startswith(schema.PROFILE_PREFIXES):
            profile[key] = _metadata_value(value)
            continue
        match = re.match(r"^sp_curve_(\d+)$", key)
        if match and ":" in value:
            frac, _, sp = value.partition(":")
            try:
                curve[int(match.group(1))] = [float(frac), float(sp)]
                continue
            except ValueError:
                pass
        config[key] = _metadata_value(value)
    if curve:
        config["sp_curve"] = [curve[i] for i in sorted(curve)]
    return config, profile


def read_csv_log(path_or_text: PathOrText, *, source: Optional[str] = None, strict: bool = True,
                 transport: Optional[str] = None) -> Run:
    """Decode a device CSV export or historical CSV log into a :class:`Run`.

    ``path_or_text`` may be a path, the file bytes, or the text itself.
    Integrity checks (raising :class:`TelemetryError`): complete dump wrapper,
    transport FNV-1a checksum when the transfer carries one in raw order,
    ``sample_count`` versus rows, ``checksum_valid``, row field counts and
    numeric values.  ``strict=False`` turns row-level problems into warnings.
    """
    raw, path = _load(path_or_text)
    source = source if source is not None else path
    if raw[:4] == schema.BAL_MAGIC.to_bytes(4, "little"):
        raise TelemetryError("this is a binary BAL2 log; use read_bal()")
    pieces = raw.split(b"\n")
    offsets: List[int] = []
    position = 0
    for piece in pieces:
        offsets.append(position)
        position += len(piece) + 1
    lines = [p[:-1] if p.endswith(b"\r") else p for p in pieces]
    warnings: List[str] = []
    checks: Dict[str, Any] = {}

    begins = [(i, DUMP_BEGIN.search(line)) for i, line in enumerate(lines) if DUMP_BEGIN.search(line)]
    ends = [i for i, line in enumerate(lines) if line.startswith(DUMP_END)]
    headers = [i for i, line in enumerate(lines) if line.startswith(b"t_ms,")]
    if not headers:
        raise TelemetryError("no 't_ms,' column header: not a balance telemetry log")
    if len(headers) > 1:
        raise TelemetryError(f"{len(headers)} column headers found: the capture holds several logs; split it first")
    header_i = headers[0]
    wrapper: Dict[str, Any] = {}
    if begins:
        if len(begins) > 1:
            raise TelemetryError(f"{len(begins)} '[Balance] --- Log dump' blocks found; split the capture first")
        index, match = begins[0]
        wrapper = {"dump_bytes": int(match.group(1)),
                   "dump_samples": int(match.group(2)) if match.group(2) else None,
                   "legacy_dump": match.group(2) is None}
        if index > header_i:
            raise TelemetryError("dump wrapper begins after the column header")
        if not ends or ends[-1] < header_i:
            raise TelemetryError("incomplete transfer: '[Balance] --- End of log ---' marker missing")
    wrapper["end_marker"] = bool(ends)
    stop = ends[-1] if ends and ends[-1] > header_i else len(lines)

    header_text = lines[header_i].decode("ascii", "replace").strip()
    columns = tuple(header_text.split(","))
    bad = [c for c in columns if not _COLUMN_NAME.match(c)]
    if bad:
        raise TelemetryError(f"column header is corrupted (unexpected text {bad[0][:40]!r}); the transfer was interrupted")
    if len(set(columns)) != len(columns):
        raise TelemetryError("duplicate column names in header")

    # -- metadata ('# key=value' anywhere in the file) --------------------
    metadata: Dict[str, str] = {}
    duplicates: Dict[str, List[str]] = {}
    transport_line = config_line = None
    for i, line in enumerate(lines):
        if not line.startswith(b"#"):
            continue
        if line.startswith(CONFIG_MARKER):
            config_line = i if config_line is None else config_line
            continue
        text = line[1:].decode("utf-8", "replace").strip()
        if "=" not in text:
            continue
        key, _, value = text.partition("=")
        key, value = key.strip(), value.strip()
        if not key or key.startswith("="):
            continue
        if key == "transport_fnv1a":
            transport_line = i
        if key in metadata:
            if metadata[key] != value:
                duplicates.setdefault(key, []).append(value)
            continue
        metadata[key] = value
    if duplicates:
        warnings.append("repeated metadata keys kept first value: " + ", ".join(sorted(duplicates)))

    # -- transport checksum ------------------------------------------------
    if metadata.get("transport_checksum") == "fnv1a32":
        if transport_line is None:
            if begins:
                raise TelemetryError("transfer is missing its '# transport_fnv1a=' checksum trailer")
            checks["transport_checksum"] = "absent"
        elif transport_line > header_i:
            if config_line is None or config_line > transport_line:
                raise TelemetryError("transport checksum start marker '# === BALANCE CONFIG ===' missing")
            expected = int(metadata["transport_fnv1a"], 16)
            actual = fnv1a32(raw[offsets[config_line]:offsets[transport_line]])
            if actual != expected:
                raise TelemetryError(f"transport checksum mismatch: computed 0x{actual:08X}, trailer 0x{expected:08X}; "
                                     "the transfer was corrupted (retry the download)")
            checks["transport_checksum"] = "verified"
        else:
            # validate_telemetry.py moved every '#' line ahead of the rows and
            # dropped newlines, so the original bytes can no longer be hashed.
            checks["transport_checksum"] = "not_verifiable_cleaned_export"
    else:
        checks["transport_checksum"] = "not_present"

    # -- rows ----------------------------------------------------------------
    version = int(metadata["telemetry_schema"]) if _INT.match(metadata.get("telemetry_schema", "")) else None
    features = int(metadata["telemetry_features"]) if _INT.match(metadata.get("telemetry_features", "")) else None
    if version is not None and version >= 2 and metadata.get("checksum_valid") != "1":
        raise TelemetryError("device reported checksum_valid=%s for the stored file" % metadata.get("checksum_valid", "missing"))

    layout = schema.legacy_layout_for(columns)
    if layout is not None:
        layout_id = layout.layout_id
        column_map = {c: layout.map(c) for c in columns}
        source_format = "legacy_text_log"
    elif schema.is_canonical_header(columns):
        layout_id = "device_export"
        column_map = {c: c for c in columns}
        source_format = "device_export_raw" if begins or checks["transport_checksum"] == "verified" else "device_export_clean"
    elif version is not None and version >= 2:
        layout_id = "device_export_unknown_columns"
        column_map = {c: c if c in schema.FIELDS else "extra_" + c for c in columns}
        warnings.append("columns not in this decoder's dictionary: " +
                        ", ".join(c for c in columns if c not in schema.FIELDS))
        source_format = "device_export_raw" if begins else "device_export_clean"
    else:
        layout_id = "unknown_legacy"
        column_map = {c: ("t_ms" if c == "t_ms" else "legacy_" + c) for c in columns}
        warnings.append("unrecognised historical layout: only t_ms is mapped, other columns kept as legacy_*")
        source_format = "legacy_text_log"

    canonical = list(schema.CSV_COLUMNS)
    extra = [column_map[c] for c in columns if column_map[c] not in schema.FIELDS]
    run_columns = canonical + extra
    rows: List[Dict[str, Any]] = []
    skipped = 0
    previous_t = None
    backwards = 0
    n_columns = len(columns)
    targets = [column_map[c] for c in columns]
    int_targets = [t in schema.INT_FIELDS for t in targets]
    for i in range(header_i + 1, stop):
        line = lines[i]
        if not line.strip() or line.startswith(b"#"):
            continue
        first = line[:1]
        if not (first.isdigit() or first == b"-"):
            skipped += 1
            continue
        cells = line.decode("ascii", "replace").split(",")
        if len(cells) != n_columns:
            message = f"line {i + 1}: {len(cells)} fields, expected {n_columns}"
            if strict:
                raise TelemetryError(message)
            warnings.append(message)
            continue
        row: Dict[str, Any] = {}
        try:
            for target, is_int, token in zip(targets, int_targets, cells):
                token = token.strip()
                if token == "":
                    row[target] = None
                elif is_int:
                    row[target] = int(token) if _INT.match(token) else int(float(token))
                else:
                    row[target] = _typed(token) if target.startswith(("legacy_", "extra_")) else float(token)
        except ValueError as exc:
            message = f"line {i + 1}: non-numeric value {str(exc)[:40]!r}"
            if strict:
                raise TelemetryError(message) from None
            warnings.append(message)
            continue
        t = row.get("t_ms")
        if t is None:
            raise TelemetryError(f"line {i + 1}: empty t_ms")
        if previous_t is not None and t < previous_t:
            backwards += 1
        previous_t = t
        rows.append(row)
    if skipped:
        warnings.append(f"{skipped} non-data lines between the header and the end of the log were ignored")
    if backwards:
        warnings.append(f"t_ms runs backward {backwards} time(s)")
    if not rows:
        raise TelemetryError("no sample rows after the column header")
    expected_count = metadata.get("sample_count")
    if expected_count is not None and _INT.match(expected_count) and int(expected_count) != len(rows):
        raise TelemetryError(f"truncated transfer: sample_count={expected_count} but {len(rows)} rows present")
    if wrapper.get("dump_samples") is not None and wrapper["dump_samples"] != len(rows):
        message = f"dump announced {wrapper['dump_samples']} samples but {len(rows)} rows present"
        if version is not None and version >= 2:
            raise TelemetryError(message)
        # Pre-binary firmware printed its RAM counter, which is 0 after a reboot.
        warnings.append(message + " (pre-binary firmware printed its RAM sample counter)")
    checks["rows"] = len(rows)
    checks["sample_count"] = "matches" if expected_count is not None else "not_recorded"
    checks["device_checksum"] = ("reported_valid" if metadata.get("checksum_valid") == "1"
                                 else "not_recorded")
    checks["non_data_lines_ignored"] = skipped
    checks["t_ms_backward_steps"] = backwards

    config, profile = split_metadata(metadata)
    header: Dict[str, Any] = {}
    for key in ("build_date", "build_time", "test_note", "end_reason", "checksum"):
        if key in metadata:
            header[key] = metadata[key]
    for key in ("run_start_uptime_ms", "run_end_uptime_ms", "run_duration_ms", "sample_count"):
        if _INT.match(metadata.get(key, "")):
            header[key] = int(metadata[key])
    digest = hashlib.sha256(raw).hexdigest()
    if transport is None and source:
        transport = {".wire": "wifi", ".serial": "usb_serial"}.get(Path(source).suffix.lower())
    entry = {"path": source, "sha256": digest, "bytes": len(raw), "format": source_format}
    if transport:
        entry["transport"] = transport
    run = Run(
        metadata=metadata,
        config=config,
        columns=run_columns,
        rows=rows,
        provenance={
            "source_format": source_format,
            "layout": layout_id,
            "sources": [entry] if source is not None else [],
            "checks": checks,
            "wrapper": wrapper,
            "sha256": digest,
            "profile": profile,
        },
        schema_version=version,
        features=features,
        header=header,
        source_columns=list(columns),
        column_map=column_map,
        warnings=warnings,
        float32=False,
    )
    if layout is not None:
        run.provenance["legacy_firmware"] = layout.firmware
    return run

"""Raw on-robot balance log (``/bal_log.bin``, magic "BAL2") reader and writer.

File = ``BalanceLogFileHeader`` (388 bytes, little-endian) followed by
``sample_count`` x ``sample_size`` ``BalanceSample`` records.  ``checksum`` is
FNV-1a 32 over the sample bytes only.  See ``schema.py`` for the layouts and
``docs/TELEMETRY_FORMAT.md`` for the contract.
"""
from __future__ import annotations

import hashlib
from typing import Any, Dict, Iterable, List, Optional

from . import schema
from .model import Run, TelemetryError

_SNAPSHOT_FLOATS = [name for name, code, _ in schema.CONFIG_SPEC if code == "f"]


def fnv1a32(data: bytes, value: int = schema.FNV_OFFSET) -> int:
    """FNV-1a 32-bit hash (offset 2166136261, prime 16777619), as in the firmware."""
    prime = schema.FNV_PRIME
    for byte in data:
        value = ((value ^ byte) * prime) & 0xFFFFFFFF
    return value


def _cstr(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("utf-8", "replace")


def parse_header(data: bytes) -> Dict[str, Any]:
    """Decode the fixed 388-byte header (no validation beyond length)."""
    if len(data) < schema.HEADER_SIZE:
        raise TelemetryError(f"BAL2 file is {len(data)} bytes; the header alone is {schema.HEADER_SIZE}")
    names = [n for n, _ in schema.HEADER_SPEC if n != "_pad"]
    header = dict(zip(names, schema.HEADER_STRUCT.unpack_from(data, 0)))
    for key in ("build_date", "build_time", "test_note", "end_reason"):
        header[key] = _cstr(header[key])
    raw_config = schema.CONFIG_STRUCT.unpack_from(data, schema.CONFIG_OFFSET)
    config: Dict[str, Any] = {}
    index = 0
    for name, code, _ in schema.CONFIG_SPEC:
        if code == "6f":
            config[name] = list(raw_config[index:index + 6])
            index += 6
        else:
            value = raw_config[index]
            config[name] = list(value) if code == "3s" else value
            index += 1
    header["config"] = config
    return header


def _config_metadata(config: Dict[str, Any], features: int, schema_version: int) -> Dict[str, str]:
    """Config lines exactly as dumpLog prints them (same keys, order and precision)."""
    out: Dict[str, str] = {}

    def put(name: str) -> None:
        out[name] = schema.CONFIG_FORMATS[name] % config[name]

    for name in ("inner_kp", "inner_kd", "drift_vel_kp", "drift_max_vel", "ramp_drift_kp", "ramp_drift_max_vel",
                 "vel_sp_kp", "vel_sp_kp_low", "vel_sp_knee", "vel_sp_ki", "sp_offset_max", "ramp_sp_offset_max",
                 "sp_offset_rate", "vel_filter_alpha", "stored_trim", "glide_vel_err", "glide_ki_boost",
                 "speed_acc_rad", "speed_current_limit"):
        put(name)
    for i in range(min(int(config["curve_len"]), schema_curve_points())):
        out[f"sp_curve_{i}"] = "%.2f:%.2f" % (config["curve_frac"][i], config["curve_sp"][i])
    for name in ("base_sp_fwd", "base_sp_tip", "base_sp_center", "base_sp_rate_max", "ramp_vel_slow", "comp_alpha",
                 "max_drive_speed", "capture_settle_ms", "arm_hold_max_ms", "arm_return_speed", "arm_assist_thresh",
                 "arm_assist_gain", "arm_range_pos", "arm_range_neg", "arm_tau_in", "arm_tau_out",
                 "arm_emergency_cmd_frac", "yaw_sync_kp", "yaw_sync_max", "log_duration_ms", "balance_loop_hz",
                 "control_loop_hz", "pos_gate_err", "shed_vel_start", "shed_vel_full"):
        put(name)
    if features & 16:
        reserved = config["config_reserved"]
        out["startup_recovery_speed"] = "%.1f" % schema.f32(reserved[0] * schema.f32(0.1))
        out["startup_recovery_force_speed"] = "%.1f" % schema.f32(reserved[1] * schema.f32(0.1))
        out["startup_recovery_confirm_ms"] = "%u" % (reserved[2] * 10)
    return out


def schema_curve_points() -> int:
    return 6  # BALANCE_LOG_MAX_CURVE_POINTS


def read_bal(data: bytes, *, strict: bool = True, source: Optional[str] = None) -> Run:
    """Parse and validate a raw BAL2 balance log.

    Checks magic, header_size, the schema/sample_size pair, that the file holds
    exactly ``sample_count`` records and the FNV-1a sample checksum.  Any
    failure raises :class:`TelemetryError`; with ``strict=False`` a checksum
    mismatch or trailing bytes are recorded in ``run.warnings`` instead
    (forensic use only).
    """
    data = bytes(data)
    header = parse_header(data)
    if header["magic"] != schema.BAL_MAGIC:
        raise TelemetryError(f"not a BAL2 balance log: magic 0x{header['magic']:08X}, expected 0x{schema.BAL_MAGIC:08X}")
    if header["header_size"] != schema.HEADER_SIZE:
        raise TelemetryError(f"unsupported header_size {header['header_size']} (expected {schema.HEADER_SIZE})")
    version = header["schema_version"]
    try:
        expected_size = schema.sample_size(version)
    except ValueError as exc:
        raise TelemetryError(str(exc)) from None
    if header["sample_size"] != expected_size:
        raise TelemetryError(f"schema {version} requires {expected_size}-byte samples, header says {header['sample_size']}")
    count = header["sample_count"]
    body = data[schema.HEADER_SIZE:]
    needed = count * expected_size
    warnings: List[str] = []
    if len(body) < needed:
        raise TelemetryError(f"truncated BAL2 file: {count} samples need {needed} bytes, only {len(body)} present")
    if len(body) > needed:
        message = f"{len(body) - needed} unexpected trailing bytes after {count} samples"
        if strict:
            raise TelemetryError(message)
        warnings.append(message)
    samples = body[:needed]
    checksum = fnv1a32(samples)
    checksum_valid = checksum == header["checksum"]
    if not checksum_valid:
        message = (f"sample checksum mismatch: computed 0x{checksum:08X}, header 0x{header['checksum']:08X}")
        if strict:
            raise TelemetryError(message)
        warnings.append(message)
    features = header["reserved"]
    present = set(schema.present_fields(version, features))
    rows = []
    for offset in range(0, needed, expected_size):
        sample = schema.decode_sample(samples[offset:offset + expected_size], version, features)
        rows.append({name: sample[name] for name in schema.CSV_COLUMNS})
    config = header["config"]
    metadata: Dict[str, str] = {
        "telemetry_features": str(features),
        "telemetry_schema": str(version),
        "sample_size_bytes": str(header["sample_size"]),
        "sample_count": str(count),
        "checksum": "0x%08X" % header["checksum"],
        "checksum_valid": "1" if checksum_valid else "0",
        "build_date": header["build_date"],
        "build_time": header["build_time"],
        "run_start_uptime_ms": str(header["start_uptime_ms"]),
        "run_end_uptime_ms": str(header["end_uptime_ms"]),
        "run_duration_ms": str((header["end_uptime_ms"] - header["start_uptime_ms"]) & 0xFFFFFFFF),
        "end_reason": header["end_reason"] or "unknown",
        "test_note": header["test_note"] or "none",
        "motor_mode": "speed",
    }
    metadata.update(_config_metadata(config, features, version))
    typed_config: Dict[str, Any] = {name: config[name] for name, _, fmt in schema.CONFIG_SPEC if fmt}
    typed_config["sp_curve"] = [[config["curve_frac"][i], config["curve_sp"][i]]
                                for i in range(min(int(config["curve_len"]), schema_curve_points()))]
    if features & 16:
        typed_config["startup_recovery_speed"] = float(metadata["startup_recovery_speed"])
        typed_config["startup_recovery_force_speed"] = float(metadata["startup_recovery_force_speed"])
        typed_config["startup_recovery_confirm_ms"] = int(metadata["startup_recovery_confirm_ms"])
    header_out = {k: v for k, v in header.items() if k != "config"}
    header_out["computed_checksum"] = checksum
    run = Run(
        metadata=metadata,
        config=typed_config,
        rows=rows,
        provenance={
            "source_format": "bal2",
            "layout": f"bal2_schema{version}",
            "sources": [{"path": source, "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data),
                         "format": "bal2"}] if source is not None else [],
            "checks": {"magic": "ok", "header_size": "ok", "sample_size": "ok",
                       "sample_count": "ok", "device_checksum": "verified" if checksum_valid else "MISMATCH"},
            "sha256": hashlib.sha256(data).hexdigest(),
        },
        schema_version=version,
        features=features,
        header=header_out,
        source_columns=[c for c in schema.CSV_COLUMNS if c in present],
        column_map={c: c for c in schema.CSV_COLUMNS if c in present},
        warnings=warnings,
        float32=True,
    )
    return run


def encode_bal(samples: Iterable[Dict[str, Any]], *, schema_version: int = schema.CURRENT_SCHEMA,
               features: int = 65535, start_uptime_ms: int = 0, end_uptime_ms: Optional[int] = None,
               build_date: str = "", build_time: str = "", test_note: str = "", end_reason: str = "",
               config: Optional[Dict[str, Any]] = None, checksum: Optional[int] = None,
               magic: int = schema.BAL_MAGIC, header_size: int = schema.HEADER_SIZE,
               sample_size: Optional[int] = None) -> bytes:
    """Build a BAL2 file from header fields and sample dicts (test/simulator helper).

    Missing sample fields are written as 0; missing config fields as 0 (with
    balance/control loop rates 200/50 Hz).  ``checksum``, ``magic``,
    ``header_size`` and ``sample_size`` may be overridden to build corrupt files.
    """
    try:
        size = schema.sample_size(schema_version)
        layout_schema = schema_version
    except ValueError:  # deliberately unsupported schema for negative tests
        size, layout_schema = schema.SAMPLE_SIZE_V4, schema.CURRENT_SCHEMA
    payload = b"".join(schema.encode_sample(s, layout_schema) for s in samples)
    count = len(payload) // size
    if end_uptime_ms is None:
        end_uptime_ms = start_uptime_ms
    cfg: Dict[str, Any] = {name: 0 for name, _, fmt in schema.CONFIG_SPEC if fmt}
    cfg.update({"balance_loop_hz": 200, "control_loop_hz": 50, "curve_len": 0,
                "config_reserved": [0, 0, 0], "curve_frac": [0.0] * 6, "curve_sp": [0.0] * 6})
    if config:
        cfg.update(config)
        curve = config.get("sp_curve")
        if curve is not None:
            cfg["curve_len"] = len(curve)
            cfg["curve_frac"] = [float(p[0]) for p in curve] + [0.0] * (6 - len(curve))
            cfg["curve_sp"] = [float(p[1]) for p in curve] + [0.0] * (6 - len(curve))
    values: List[Any] = []
    for name, code, _ in schema.CONFIG_SPEC:
        if code == "6f":
            values.extend(float(v) for v in cfg[name])
        elif code == "3s":
            values.append(bytes(int(v) & 0xFF for v in cfg[name]))
        elif code == "f":
            values.append(float(cfg[name]))
        else:
            values.append(int(cfg[name]))
    config_bytes = schema.CONFIG_STRUCT.pack(*values)

    def text(value: str, length: int) -> bytes:
        raw = value.encode("utf-8")[:length - 1]
        return raw + b"\0" * (length - len(raw))

    header = schema.HEADER_STRUCT.pack(
        magic, schema_version, header_size, size if sample_size is None else sample_size, features, count,
        start_uptime_ms, end_uptime_ms, fnv1a32(payload) if checksum is None else checksum,
        text(build_date, 12), text(build_time, 9), text(test_note, 64), text(end_reason, 48))
    return header + config_bytes + payload


def iter_samples(data: bytes, schema_version: int = schema.CURRENT_SCHEMA,
                 features: Optional[int] = None):
    """Decode a concatenation of raw sample records (e.g. a live stream buffer)."""
    size = schema.sample_size(schema_version)
    if len(data) % size:
        raise TelemetryError(f"{len(data)} bytes is not a whole number of {size}-byte samples")
    for offset in range(0, len(data), size):
        yield schema.decode_sample(data[offset:offset + size], schema_version, features)

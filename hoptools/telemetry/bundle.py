"""Hopscotch Telemetry Format (HTF) v1 run bundles.

A bundle is a directory ``<run_id>/`` holding ``run.json`` (metadata, config,
summary, events, outcome, provenance), ``digest.csv`` (~10 Hz, LLM-sized) and,
optionally, ``samples.csv`` (full rate, canonical columns).  The format is
specified in ``docs/TELEMETRY_FORMAT.md``.
"""
from __future__ import annotations

import csv
import hashlib
import io
import json
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Union

from . import analysis, schema
from .balfile import read_bal
from .csvlog import read_csv_log
from .model import Run, TelemetryError

FORMAT = "htf-1"
DECODER = "hoptools.telemetry 1.0"
PathLike = Union[str, Path]


# ---------------------------------------------------------------------------
# Loading any supported source
# ---------------------------------------------------------------------------
def detect_format(data: bytes, name: str = "") -> str:
    """'bal2' for the binary log, otherwise 'text' (CSV export or historical CSV)."""
    if data[:4] == schema.BAL_MAGIC.to_bytes(4, "little"):
        return "bal2"
    if name.lower().endswith(".bal") or name.lower().endswith(".bin"):
        return "bal2"
    return "text"


def load_file(path: PathLike, *, display_path: Optional[str] = None) -> Run:
    """Decode a ``.bal``/``.bin``, ``.csv``, ``.wire`` or ``.serial`` file into a Run."""
    path = Path(path)
    data = path.read_bytes()
    shown = display_path if display_path is not None else str(path)
    if detect_format(data, path.name) == "bal2":
        return read_bal(data, source=shown)
    return read_csv_log(data, source=shown, transport={".wire": "wifi", ".serial": "usb_serial"}.get(path.suffix.lower()))


# ---------------------------------------------------------------------------
# Run identity
# ---------------------------------------------------------------------------
def _label(text: Optional[str]) -> str:
    if not text:
        return ""
    text = re.sub(r"_wifi$", "", text)
    return re.sub(r"[^A-Za-z0-9_-]+", "-", text).strip("-_")


def derive_run_id(stem: str) -> Dict[str, Optional[str]]:
    """Stable run id and capture date from a source file stem.

    ``bal_20260921T030552Z_slow_comparison_wifi`` -> ``2026-09-21T030552Z_slow_comparison``;
    ``bal_20260409_220324`` -> ``2026-04-09T220324``; stems without a date become
    ``undated_<stem>``.  The trailing ``_wifi`` transport tag is dropped (the
    transport is kept in provenance) and the original stem is stored alongside.
    """
    match = re.match(r"^bal_(\d{4})(\d{2})(\d{2})T(\d{2})(\d{2})(\d{2})Z(?:_(.*))?$", stem)
    if match:
        y, mo, d, h, mi, s, label = match.groups()
        run_id = f"{y}-{mo}-{d}T{h}{mi}{s}Z"
        date, basis = f"{y}-{mo}-{d}T{h}:{mi}:{s}Z", "filename timestamp (UTC, download time)"
    else:
        match = re.match(r"^bal_(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})(?:_(.*))?$", stem)
        if match:
            y, mo, d, h, mi, s, label = match.groups()
            run_id = f"{y}-{mo}-{d}T{h}{mi}{s}"
            date = f"{y}-{mo}-{d}T{h}:{mi}:{s}"
            basis = "filename timestamp (local time, zone not recorded; download time)"
        else:
            match = re.match(r"^bal_(\d{4})(\d{2})(\d{2})(?:_(.*))?$", stem)
            if match:
                y, mo, d, label = match.groups()
                run_id, date, basis = f"{y}-{mo}-{d}", f"{y}-{mo}-{d}", "filename date (download day)"
            else:
                label = None
                run_id, date, basis = "undated_" + _label(stem), None, "no date in filename"
                return {"run_id": run_id, "date": date, "date_basis": basis}
    clean = _label(label)
    if clean:
        run_id += "_" + clean
    if clean and "undated" in clean:
        basis += "; the label says the run itself is undated"
    return {"run_id": run_id, "date": date, "date_basis": basis}


def source_stem(path: str) -> str:
    name = Path(path).name
    for suffix in (".csv", ".wire", ".serial", ".bal", ".bin"):
        if name.lower().endswith(suffix):
            return name[: -len(suffix)]
    return Path(name).stem


# ---------------------------------------------------------------------------
# Document construction
# ---------------------------------------------------------------------------
def columns_doc(run: Run) -> Dict[str, Any]:
    """Recorded columns with units, plus the samples.csv columns this source lacks."""
    present: Dict[str, str] = {}
    absent: List[str] = []
    legacy: Dict[str, str] = {}
    for name in run.columns:
        if run.has(name):
            present[name] = schema.column_unit(name)
        else:
            absent.append(name)
        if name.startswith("legacy_"):
            info = schema.LEGACY_COLUMNS.get(name[len("legacy_"):])
            legacy[name] = info.description if info else "historical column with no canonical equivalent"
    out: Dict[str, Any] = {"present": present, "absent": absent}
    if legacy:
        out["legacy"] = legacy
    return out


def samples_sha256(run: Run) -> str:
    return hashlib.sha256(run.samples_csv().encode("utf-8")).hexdigest()


def dedupe_key(run: Run) -> str:
    """Hash of the rows quantized to export precision; equal for copies of one stored run."""
    return hashlib.sha256(run.canonical_rows_text().encode("utf-8")).hexdigest()


def _recorded_duration(header: Dict[str, Any]) -> Optional[float]:
    if "run_duration_ms" in header:
        return round(header["run_duration_ms"] / 1000.0, 3)
    if "start_uptime_ms" in header and "end_uptime_ms" in header:
        return round(((header["end_uptime_ms"] - header["start_uptime_ms"]) & 0xFFFFFFFF) / 1000.0, 3)
    return None


def run_document(run: Run, run_id: str, *, date: Optional[str] = None, date_basis: Optional[str] = None,
                 source_stem_text: Optional[str] = None, sources: Optional[List[Dict[str, Any]]] = None,
                 operator_notes: Optional[List[Dict[str, str]]] = None) -> Dict[str, Any]:
    """Build the ``run.json`` document for a decoded run."""
    summary = analysis.summarize(run)
    evts = analysis.events(run)
    result = analysis.outcome(run, summary)
    meta = run.metadata
    firmware: Dict[str, Any] = {
        "telemetry_schema": run.schema_version,
        "telemetry_features": run.features,
        "features_decoded": schema.decode_features(run.features),
        "sample_size_bytes": int(meta["sample_size_bytes"]) if meta.get("sample_size_bytes", "").isdigit() else None,
        "build_date": meta.get("build_date"),
        "build_time": meta.get("build_time"),
        "device_checksum": meta.get("checksum"),
        "checksum_valid": None if "checksum_valid" not in meta else meta["checksum_valid"] == "1",
    }
    if run.provenance.get("legacy_firmware"):
        firmware["legacy_layout_firmware"] = run.provenance["legacy_firmware"]
    provenance = {
        "source_format": run.provenance.get("source_format"),
        "layout": run.provenance.get("layout"),
        "sources": sources if sources is not None else run.provenance.get("sources", []),
        "checks": run.provenance.get("checks", {}),
        "decoder": DECODER,
        "samples_csv_sha256": samples_sha256(run),
        "dedupe_sha256": dedupe_key(run),
    }
    if run.provenance.get("wrapper"):
        provenance["dump_wrapper"] = run.provenance["wrapper"]
    rows = run.rows
    header = run.header
    doc: Dict[str, Any] = {
        "format": FORMAT,
        "run_id": run_id,
        "source_stem": source_stem_text,
        "date": date,
        "date_basis": date_basis,
        "note": run.test_note,
        "operator_notes": operator_notes or [],
        "outcome": result,
        "end_reason": run.end_reason,
        "duration_s": summary.get("duration_s"),
        "recorded_duration_s": _recorded_duration(header),
        "samples": len(rows),
        "sample_rate_hz": summary.get("sample_rate_hz"),
        "start": {"t_ms": rows[0]["t_ms"] if rows else None,
                  "uptime_ms": header.get("run_start_uptime_ms", header.get("start_uptime_ms")),
                  "state": run.state_name(rows[0].get("state")) if rows else None},
        "end": {"t_ms": rows[-1]["t_ms"] if rows else None,
                "uptime_ms": header.get("run_end_uptime_ms", header.get("end_uptime_ms")),
                "state": run.state_name(rows[-1].get("state")) if rows else None},
        "firmware": firmware,
        "summary": summary,
        "events": evts,
        "config": run.config,
        "profile": run.provenance.get("profile", {}),
        "metadata": run.metadata,
        "columns": columns_doc(run),
        "source_columns": run.source_columns,
        "column_map": {k: v for k, v in run.column_map.items() if k != v},
        "digest": {"file": "digest.csv", "period_ms": analysis.DIGEST_PERIOD_MS,
                   "columns": {c: analysis.DIGEST_UNITS[c] for c in analysis.DIGEST_COLUMNS},
                   "selection": "first sample of each 100 ms bucket plus every state, lowering-phase or marker change and the last sample"},
        "provenance": provenance,
        "warnings": run.warnings,
    }
    return doc


def _json_safe(value: Any) -> Any:
    if isinstance(value, float) and (value != value or value in (float("inf"), float("-inf"))):
        return None
    if isinstance(value, dict):
        return {k: _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    return value


def dumps_json(doc: Any) -> str:
    """Deterministic JSON text (insertion order, NaN/inf as null, UTF-8)."""
    return json.dumps(_json_safe(doc), indent=1, ensure_ascii=False, allow_nan=False) + "\n"


def digest_csv(run: Run) -> str:
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(analysis.DIGEST_COLUMNS)
    writer.writerows(analysis.digest_rows(run))
    return out.getvalue()


def _write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = text.encode("utf-8")
    if path.exists() and path.read_bytes() == data:
        return
    path.write_bytes(data)


def write_bundle(run: Run, out_dir: PathLike, *, run_id: Optional[str] = None, include_samples: bool = True,
                 document: Optional[Dict[str, Any]] = None) -> Path:
    """Write ``<out_dir>/<run_id>/{run.json,digest.csv[,samples.csv]}`` and return the bundle path."""
    if document is None:
        sources = run.provenance.get("sources", [])
        stem = source_stem(sources[0]["path"]) if sources and sources[0].get("path") else None
        ident = derive_run_id(stem) if stem else {"run_id": run_id or "run", "date": None, "date_basis": "unknown"}
        document = run_document(run, run_id or ident["run_id"], date=ident["date"], date_basis=ident["date_basis"],
                                source_stem_text=stem)
    bundle = Path(out_dir) / document["run_id"]
    _write(bundle / "run.json", dumps_json(document))
    _write(bundle / "digest.csv", digest_csv(run))
    if include_samples:
        _write(bundle / "samples.csv", run.samples_csv())
    return bundle


def bundle_from_file(path: PathLike, out_dir: PathLike, *, include_samples: bool = True) -> Path:
    """Decode any supported file (``.bal``/``.csv``/``.wire``/``.serial``) and write its bundle."""
    run = load_file(path)
    return write_bundle(run, out_dir, include_samples=include_samples)


def read_bundle(bundle: PathLike) -> Dict[str, Any]:
    """Load ``run.json`` of a bundle directory (or the run.json path itself)."""
    bundle = Path(bundle)
    if bundle.is_dir():
        bundle = bundle / "run.json"
    doc = json.loads(bundle.read_text(encoding="utf-8"))
    if doc.get("format") != FORMAT:
        raise TelemetryError(f"{bundle} is not an {FORMAT} run.json")
    return doc


# ---------------------------------------------------------------------------
# Text summary
# ---------------------------------------------------------------------------
def _join(items: Sequence[str]) -> str:
    return ", ".join(items) if items else "none"


def text_summary(doc: Dict[str, Any], max_events: int = 40) -> str:
    """Compact plain-text summary of a run.json document for prompts and humans."""
    s = doc.get("summary", {})
    fw = doc.get("firmware", {})
    prov = doc.get("provenance", {})
    out = [f"Run {doc['run_id']} ({doc['format']})"]
    sources = prov.get("sources", [])
    primary = sources[0]["path"] if sources else "?"
    extra = f" (+{len(sources) - 1} duplicate source(s))" if len(sources) > 1 else ""
    out.append(f"Source: {primary}{extra}; format {prov.get('source_format')}, layout {prov.get('layout')}")
    schema_text = f"schema {fw.get('telemetry_schema')}" if fw.get("telemetry_schema") is not None else "pre-binary text log"
    build = " ".join(x for x in (fw.get("build_date"), fw.get("build_time")) if x)
    out.append(f"Firmware: {schema_text}, features {fw.get('telemetry_features')}" + (f", build {build}" if build else "")
               + (f", legacy firmware {fw['legacy_layout_firmware']}" if fw.get("legacy_layout_firmware") else ""))
    out.append(f"Date: {doc.get('date') or 'unknown'} ({doc.get('date_basis')})")
    out.append(f"Duration {doc.get('duration_s')} s, {doc.get('samples')} samples at {doc.get('sample_rate_hz')} Hz; "
               f"end_reason={doc.get('end_reason') or 'not recorded'}; note={doc.get('note') or 'none'}")
    oc = doc.get("outcome", {})
    out.append(f"Outcome (heuristic): {oc.get('label')} [{oc.get('confidence')}]"
               + (f" {oc['detail']}" if oc.get("detail") else "") + (f" phase={oc['phase']}" if oc.get("phase") else ""))
    for item in oc.get("outcome_basis", []):
        out.append(f"  - {item}")
    states = s.get("time_in_state", {})
    out.append("Time in state: " + _join([f"{k} {v['s']} s (from {v['first_at_s']} s)" for k, v in states.items()]))
    tilt = s.get("tilt", {})
    if tilt:
        out.append("Tilt: " + _join([f"{k}={v}" for k, v in tilt.items()]))
    for block in ("wheels", "arms", "power", "saturation", "timing"):
        if s.get(block):
            out.append(f"{block.capitalize()}: " + _join([f"{k}={v}" for k, v in s[block].items()]))
    if s.get("diag_flag_samples"):
        out.append("Diag flag samples: " + _join([f"{k}={v}" for k, v in s["diag_flag_samples"].items()]))
    if s.get("lowering"):
        low = s["lowering"]
        out.append(f"Lowering: phases {_join(low['phases_reached'])}; final {low['final_phase']}; fast={low['fast_lowering']}")
    evts = doc.get("events", [])
    out.append(f"Events ({len(evts)}):")
    for event in evts[:max_events]:
        detail = ", ".join(f"{k}={v}" for k, v in event.items() if k not in ("t_ms", "t_s", "type"))
        out.append(f"  t={event['t_s']:.3f}s {event['type']}" + (f" {detail}" if detail else ""))
    if len(evts) > max_events:
        out.append(f"  ... {len(evts) - max_events} more in run.json")
    notes = doc.get("operator_notes", [])
    if notes:
        out.append("Operator/analysis notes (quoted):")
        for note in notes[:6]:
            out.append(f"  \"{note['quote']}\" -- {note['source']}:{note['line']}")
    if doc.get("warnings"):
        out.append("Warnings: " + "; ".join(doc["warnings"]))
    return "\n".join(out) + "\n"

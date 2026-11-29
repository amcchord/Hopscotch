"""Clock alignment between camera video, host time and robot telemetry (pure functions).

One timeline: **host time** = Unix seconds on this computer's NTP-synced clock,
the same clock as ``host_time`` in ``hop link watch --jsonl`` / ``JsonlRecorder``.

* Video: ``host_time = video_time + clock.offset`` where ``video_time`` is the
  presentation time in ``video.mkv`` (0 = first frame). ``offset`` comes from
  the camera's burned-in clock (OSD): the frames where the seconds digit
  changes were captured on whole seconds of the camera's (console-NTP) clock.
  The arrival time of frames at the host bounds the latency and picks the
  whole second. Without a usable OSD, ``offset`` falls back to
  arrival minus a nominal latency (less accurate; flagged in recording.json).
* Robot telemetry: each live sample has the run-relative ``t_ms``; per run
  ``host_time = t_ms / 1000 + robot_offset`` with ``robot_offset`` the lower
  envelope of ``host_time - t_ms / 1000`` (least-delayed Bluetooth arrival).
  A ``.bal`` download of the same run shares ``t_ms``, so the same offset maps it.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable

NOMINAL_LATENCY_S = {"medium": 0.40, "high": 0.40, "low": 0.40}   # measured 2026-11-28, see docs/CAMERA.md
MIN_LATENCY_S = 0.05
PHASE_WINDOW_S = 0.06


# ---------------------------------------------------------------------------
# video clock
# ---------------------------------------------------------------------------
def arrival_offset(reports: Iterable[tuple[float, float]]) -> float | None:
    """Lower envelope of host_receipt - media_time over ffmpeg progress reports (media_time > 0)."""
    offsets = [h - m for h, m in reports if m is not None and m > 0]
    return min(offsets) if offsets else None


def _circ(d: float) -> float:
    """Wraps a phase difference into [-0.5, 0.5)."""
    return (d + 0.5) % 1.0 - 0.5


@dataclass
class PhaseFit:
    phase: float          # media-time fraction at which tick frames occur (circular mean)
    support: int          # ticks within PHASE_WINDOW_S of it
    candidates: int
    spread_s: float       # RMS of supporting ticks around the phase


def tick_phase(ticks: list[float], *, min_support: int = 3) -> PhaseFit | None:
    """Robust 1 Hz phase of OSD seconds ticks; None if no consistent cluster."""
    if not ticks:
        return None
    phases = [t % 1.0 for t in ticks]
    best: list[float] = []
    for c in phases:
        members = [p for p in phases if abs(_circ(p - c)) <= PHASE_WINDOW_S]
        if len(members) > len(best):
            best = members
    if len(best) < min_support:
        return None
    ref = best[0]
    mean = (ref + sum(_circ(p - ref) for p in best) / len(best)) % 1.0
    spread = math.sqrt(sum(_circ(p - mean) ** 2 for p in best) / len(best))
    return PhaseFit(phase=mean, support=len(best), candidates=len(ticks), spread_s=spread)


def detect_ticks(counts: list[tuple[float, int]], *, pixels: int, duration_s: float,
                 keyframes: Iterable[float] = ()) -> list[float]:
    """Frames whose binarized OSD crop changed like a digit flip (keyframe transients excluded)."""
    keys = {round(k, 3) for k in keyframes}
    usable = [(t, c) for t, c in counts if round(t, 3) not in keys]
    if not usable:
        return []
    expected = max(1, int(duration_s))
    top = sorted((c for _, c in usable), reverse=True)[:expected]
    typical = top[len(top) // 2] if top else 0
    threshold = max(0.04 * pixels, 0.35 * typical, 3)
    return [t for t, c in usable if c >= threshold]


def solve_offset(arrival: float, tick_phase_s: float, fps: float | None,
                 min_latency: float = MIN_LATENCY_S) -> tuple[float, float]:
    """(offset, latency): host_time = video_time + offset, consistent with the OSD phase and arrival.

    A tick frame is the first frame captured after a whole second, so on
    average it lands half a frame after the boundary; the boundary's media
    phase is ``tick_phase - 0.5 / fps``. Capture precedes arrival by at least
    ``min_latency``; the latest whole second satisfying that is chosen.
    """
    boundary = tick_phase_s - (0.5 / fps if fps else 0.0)
    n = math.floor(arrival - min_latency + boundary)
    offset = n - boundary
    return offset, arrival - offset


@dataclass
class VideoClock:
    offset: float                     # host_time = video_time + offset
    method: str                       # "osd" or "arrival_nominal_latency"
    latency_s: float | None = None    # capture -> host arrival
    uncertainty_s: float = 0.1
    details: dict[str, Any] = field(default_factory=dict)

    def host(self, video_time: float) -> float:
        return video_time + self.offset

    def video(self, host_time: float) -> float:
        return host_time - self.offset

    @classmethod
    def from_recording(cls, rec: dict[str, Any]) -> "VideoClock":
        clock = rec.get("clock")
        if not clock or clock.get("offset") is None:
            raise ValueError("recording.json has no clock; run `./hop camera calibrate DIR`")
        return cls(offset=float(clock["offset"]), method=clock.get("method", "?"), latency_s=clock.get("latency_s"),
                   uncertainty_s=float(clock.get("uncertainty_s", 0.1)), details=clock)


def load_recording(path: Path | str) -> tuple[Path, dict[str, Any]]:
    """Accepts a recording directory or its recording.json; returns (directory, document)."""
    p = Path(path)
    doc_path = p / "recording.json" if p.is_dir() else p
    if not doc_path.is_file():
        raise FileNotFoundError(f"{doc_path} not found (expected a `hop camera record` directory)")
    return doc_path.parent, json.loads(doc_path.read_text())


# ---------------------------------------------------------------------------
# robot telemetry (JSONL from JsonlRecorder / hop link watch --jsonl)
# ---------------------------------------------------------------------------
@dataclass
class Telemetry:
    samples: list[dict[str, Any]] = field(default_factory=list)    # kind=sample, plus "run" and "robot_time"
    statuses: list[dict[str, Any]] = field(default_factory=list)
    events: list[dict[str, Any]] = field(default_factory=list)     # event, rc_state, bridge, note
    runs: list[dict[str, Any]] = field(default_factory=list)       # per run: offset, first/last host time

    @property
    def start(self) -> float | None:
        times = [d["host_time"] for d in (*self.samples[:1], *self.statuses[:1], *self.events[:1])]
        return min(times) if times else None


def load_jsonl(path: Path | str) -> Telemetry:
    tel = Telemetry()
    with Path(path).open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                continue                       # a recorder killed mid-line leaves one partial line
            if "host_time" not in d:
                continue
            kind = d.get("kind")
            if kind == "sample":
                tel.samples.append(d)
            elif kind == "status":
                tel.statuses.append(d)
            elif kind in ("event", "rc_state", "bridge", "note"):
                tel.events.append(d)
    assign_runs(tel)
    return tel


def _t_ms(sample: dict[str, Any]) -> float | None:
    value = (sample.get("sample") or {}).get("t_ms")
    return None if value is None else float(value)


def assign_runs(tel: Telemetry) -> None:
    """Splits live samples into runs (index or t_ms restarts) and maps t_ms to host time per run.

    Samples stay in file order: JsonlRecorder writes them in arrival order from the single link
    reader thread, while host_time jitter can exceed the 20 ms sample interval.
    """
    runs: list[list[dict[str, Any]]] = []
    prev = None
    for s in tel.samples:
        t = _t_ms(s)
        if t is None:
            continue
        if prev is None or s.get("index", 0) <= prev.get("index", -1) or t < (_t_ms(prev) or 0):
            runs.append([])
        runs[-1].append(s)
        prev = s
    tel.runs = []
    for i, run in enumerate(runs):
        deltas = [s["host_time"] - _t_ms(s) / 1000.0 for s in run]
        offset = min(deltas)
        lag = sorted(d - offset for d in deltas)
        for s in run:
            s["run"] = i
            s["robot_time"] = round(_t_ms(s) / 1000.0 + offset, 6)
        tel.runs.append(dict(run=i, robot_offset=round(offset, 6), samples=len(run),
                             first_t_ms=_t_ms(run[0]), last_t_ms=_t_ms(run[-1]),
                             start_host_time=round(_t_ms(run[0]) / 1000.0 + offset, 6),
                             end_host_time=round(_t_ms(run[-1]) / 1000.0 + offset, 6),
                             arrival_lag_median_s=round(lag[len(lag) // 2], 4)))


def bal_run_offset(tel: Telemetry, bal_bytes: bytes) -> dict[str, Any] | None:
    """Finds the JSONL run whose raw live records match a .bal file; returns that run (with its offset)."""
    from hoptools.telemetry import schema
    from hoptools.telemetry.balfile import parse_header

    header = parse_header(bal_bytes)
    size = header["sample_size"]
    body = bal_bytes[schema.HEADER_SIZE:]
    records = {body[i:i + size].hex() for i in range(0, header["sample_count"] * size, size)}
    best = None
    for run in tel.runs:
        raws = [s.get("raw") for s in tel.samples if s.get("run") == run["run"]]
        hits = sum(1 for r in raws if r in records)
        if hits and (best is None or hits > best[0]):
            best = (hits, run)
    if best is None:
        return None
    return dict(best[1], matched_records=best[0])


def nearest(items: list[dict[str, Any]], t: float, key: str = "host_time", max_gap: float = 0.5) -> dict | None:
    """Item whose `key` time is closest to t (items sorted by key), or None beyond max_gap."""
    if not items:
        return None
    lo, hi = 0, len(items)
    while lo < hi:
        mid = (lo + hi) // 2
        if items[mid][key] < t:
            lo = mid + 1
        else:
            hi = mid
    best = min((items[i] for i in (lo - 1, lo) if 0 <= i < len(items)), key=lambda d: abs(d[key] - t))
    return best if abs(best[key] - t) <= max_gap else None


# ---------------------------------------------------------------------------
# time specifications for frame selection
# ---------------------------------------------------------------------------
def parse_time(spec: str, clock: VideoClock, *, tel: Telemetry | None = None, run: int | None = None,
               reference_day: datetime | None = None) -> float:
    """Returns video time for: '12.5' / 'v12.5' (video seconds), '1795910263.2' (Unix host time),
    '18:57:43.2' or ISO '2026-11-28T18:57:43.2' (local time), 'ms4520' (robot t_ms, needs telemetry;
    the last run unless `run` is given)."""
    s = spec.strip()
    if s.startswith("ms"):
        if tel is None or not tel.runs:
            raise ValueError(f"{spec!r}: robot t_ms needs --jsonl telemetry with live samples")
        r = tel.runs[-1 if run is None else run]
        return clock.video(float(s[2:]) / 1000.0 + r["robot_offset"])
    if s.startswith("v"):
        return float(s[1:])
    if ":" in s:
        if "T" in s or "-" in s[:10]:
            dt = datetime.fromisoformat(s)
        else:
            day = reference_day or datetime.fromtimestamp(clock.offset)
            dt = datetime.combine(day.date(), datetime.strptime(s, "%H:%M:%S.%f" if "." in s else "%H:%M:%S").time())
        return clock.video(dt.timestamp())
    value = float(s)
    return clock.video(value) if value > 1e9 else value

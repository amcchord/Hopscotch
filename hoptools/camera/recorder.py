"""Record the Project Camera RTSPS stream to disk with host-clock timing.

    from hoptools.camera import ProjectCamera
    with ProjectCamera().record(label="stand-test") as rec:   # output/camera/<UTC>Z_stand-test/
        rec.note("stand_up sent")                              # host-timed annotation
        ...
    print(rec.dir, rec.document["clock"])

The recording directory holds ``video.mkv`` (the camera's own HEVC stream,
copied without re-encoding; Matroska survives an interrupted recorder),
``arrival.csv`` (host receipt time vs. video time from ffmpeg progress) and
``recording.json`` (camera, stream, notes and the calibrated clock: see
``timing.py``). Audio is off unless requested. Stream URLs are never stored.
"""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Any

from . import media, timing
from .protect import ROOT, CameraError, ProjectCamera, redact

FORMAT = "hopscotch-camera-recording/1"
# Runs ffmpeg ("$@") and stops it with SIGTERM when stdin reaches EOF or ffmpeg exits on its own;
# exits with ffmpeg's status. Keeps a killed recorder from leaving ffmpeg recording.
_LIFELINE = '''exec 3<&0
"$@" </dev/null &
pid=$!
( read -r _ <&3; kill -TERM "$pid" 2>/dev/null ) &
watcher=$!
wait "$pid"
status=$?
kill "$watcher" 2>/dev/null
exit "$status"
'''
_SLUG = re.compile(r"[^A-Za-z0-9._-]+")


def default_dir(label: str | None = None, when: float | None = None) -> Path:
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(when or time.time()))
    suffix = f"_{_SLUG.sub('-', label).strip('-')}" if label else ""
    return ROOT / "output" / "camera" / f"{stamp}{suffix}"


class CameraRecorder:
    """ffmpeg stream copy of one RTSPS quality; start()/stop() or a context manager."""

    def __init__(self, camera: ProjectCamera, out_dir: Path | str | None = None, *, quality: str = "medium",
                 label: str | None = None, audio: bool = False, calibrate: bool = True,
                 max_seconds: float = 3600.0, start_timeout: float = 20.0, echo: bool = False):
        self.camera = camera
        self.quality = quality
        self.label = label
        self.audio = audio
        self.calibrate_on_stop = calibrate
        self.max_seconds = max_seconds          # ffmpeg -t backstop: an orphaned ffmpeg still stops
        self.start_timeout = start_timeout
        self.echo = echo
        self.dir = Path(out_dir) if out_dir else default_dir(label)
        self.video = self.dir / "video.mkv"
        self.reports: list[tuple[float, float]] = []
        self.notes: list[dict[str, Any]] = []
        self.document: dict[str, Any] = {}
        self._proc: subprocess.Popen | None = None
        self._stderr: list[str] = []
        self._threads: list[threading.Thread] = []
        self._first = threading.Event()
        self._ended = threading.Event()          # ffmpeg printed progress=end (stream over or stopped)
        self._lock = threading.Lock()
        self._save_lock = threading.Lock()
        self.started_at: float | None = None
        self.stopped_at: float | None = None
        self._stopping = False
        self._arrival = None

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> "CameraRecorder":
        if self.dir.exists() and any(self.dir.iterdir()):
            raise CameraError(f"{self.dir} already exists and is not empty")
        info = self.camera.info
        url = self.camera.stream_url(self.quality)
        self.dir.mkdir(parents=True, exist_ok=True)
        self._arrival = (self.dir / "arrival.csv").open("w", buffering=1)
        self._arrival.write("host_time,video_time\n")
        cmd = [media.tool("ffmpeg"), "-hide_banner", "-nostdin", "-loglevel", "warning",
               "-tls_verify", "0", "-rtsp_transport", "tcp", "-timeout", "10000000", "-i", url,
               "-map", "0:v:0", *(["-map", "0:a:0?"] if self.audio else ["-an"]), "-c", "copy",
               "-t", f"{self.max_seconds:.0f}", "-f", "matroska", "-progress", "pipe:1", "-stats_period", "0.05", str(self.video)]
        self.started_at = time.time()
        # bash holds a lifeline pipe from us: EOF (stop(), or this process dying) -> SIGTERM -> ffmpeg finalizes.
        self._proc = subprocess.Popen(["/bin/bash", "-c", _LIFELINE, "lifeline", *cmd], stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1,
                                      start_new_session=True)
        del url, cmd
        self._threads = [threading.Thread(target=self._read_progress, daemon=True),
                         threading.Thread(target=self._read_stderr, daemon=True)]
        for t in self._threads:
            t.start()
        self.document = dict(format=FORMAT, label=self.label, quality=self.quality, audio=self.audio,
                             camera=dict(name=info.name, id=info.id, type=info.type),
                             video="video.mkv", started_host_time=round(self.started_at, 6),
                             status="recording (if this persists the recorder died: ./hop camera calibrate DIR)")
        self._save()
        if not self._first.wait(self.start_timeout):
            code = self._proc.poll()
            self._terminate()
            self._close_arrival()
            self._proc = None
            message = (f"no video from {info.name!r} within {self.start_timeout:.0f} s"
                       + (f" (ffmpeg exit {code})" if code is not None else "") + self._stderr_tail())
            self.document["status"] = f"failed to start: {message}"
            self._save()
            raise CameraError(message)
        if self.echo:
            print(f"recording {info.name} ({self.quality}) -> {self.video}", flush=True)
        return self

    def note(self, text: str, host_time: float | None = None) -> dict[str, Any]:
        """Host-timed annotation (e.g. the command an agent just sent); kept in recording.json."""
        entry = dict(host_time=round(host_time if host_time is not None else time.time(), 6), text=str(text))
        with self._lock:
            self.notes.append(entry)
            if self.document:
                self.document["notes"] = list(self.notes)
        if self.document:
            self._save()                             # survives a recorder that is later killed
        return entry

    @property
    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None and not self._ended.is_set()

    @property
    def video_time(self) -> float:
        """Latest muxed video time (seconds) — how much has been recorded so far."""
        with self._lock:
            return self.reports[-1][1] if self.reports else 0.0

    def stop(self) -> dict[str, Any]:
        if self._proc is None:
            return self.document
        self._stopping = self.running
        self._terminate()
        self.stopped_at = time.time()
        for t in self._threads:
            t.join(timeout=5)
        self._close_arrival()
        doc = self.document
        doc.pop("status", None)
        code = self._proc.returncode
        doc.update(stopped_host_time=round(self.stopped_at, 6), ffmpeg_exit=code,
                   ffmpeg_ended="stopped by recorder" if self._stopping and code in (0, 255, -2, -15, 143)
                   else "stream ended or ffmpeg failed before stop", ffmpeg=media.ffmpeg_version(),
                   notes=list(self.notes))
        problems = [line for line in self._stderr if "error" in line.lower()]
        if problems:
            doc["ffmpeg_warnings"] = problems[-10:]
        try:
            doc["stream"] = media.probe(self.video)
        except CameraError as exc:
            doc["stream"] = dict(error=str(exc))
        arrival = timing.arrival_offset(self.reports)
        doc["arrival"] = dict(offset=None if arrival is None else round(arrival, 6), reports=len(self.reports),
                              method="min(host receipt - video time) over ffmpeg progress", file="arrival.csv")
        if arrival is not None:
            latency = timing.NOMINAL_LATENCY_S.get(self.quality, 0.45)
            doc["clock"] = dict(offset=round(arrival - latency, 6), method="arrival_nominal_latency",
                                latency_s=latency, uncertainty_s=0.1)
        self._save()
        self._proc = None
        if self.calibrate_on_stop and arrival is not None:
            try:
                calibrate(self.dir)
                self.document = json.loads((self.dir / "recording.json").read_text())
            except CameraError:
                # calibrate() already recorded the error and its OSD diagnostics in recording.json
                self.document = json.loads((self.dir / "recording.json").read_text())
        return self.document

    def __enter__(self) -> "CameraRecorder":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

    # -- internals ---------------------------------------------------------
    def _terminate(self) -> None:
        proc = self._proc
        if proc is None:
            return
        try:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()                   # lifeline EOF: ffmpeg gets SIGTERM and finalizes the file
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    proc.wait(timeout=5)
                    break
                except subprocess.TimeoutExpired:
                    continue

    def _read_progress(self) -> None:
        assert self._proc and self._proc.stdout
        for line in self._proc.stdout:
            now = time.time()
            if line.startswith("progress=end"):
                self._ended.set()
            if line.startswith("out_time_us="):
                value = line.split("=", 1)[1].strip()
                try:
                    media_time = int(value) / 1e6
                except ValueError:
                    continue
                if media_time > 0:
                    with self._lock:
                        self.reports.append((now, media_time))
                        if self._arrival is not None:
                            self._arrival.write(f"{now:.6f},{media_time:.6f}\n")
                    self._first.set()

    def _read_stderr(self) -> None:
        assert self._proc and self._proc.stderr
        for line in self._proc.stderr:
            self._stderr.append(redact(line.rstrip()))
            del self._stderr[:-50]

    def _stderr_tail(self) -> str:
        tail = [line for line in self._stderr if line][-5:]
        return (": " + " | ".join(tail)) if tail else ""

    def _close_arrival(self) -> None:
        with self._lock:
            if self._arrival is not None:
                self._arrival.close()
                self._arrival = None

    def _save(self) -> None:
        with self._save_lock:
            _write(self.dir, self.document)


def calibrate(rec_dir: Path | str, *, window_s: float = 30.0,
              region: tuple[float, ...] | None = None) -> dict[str, Any]:
    """Fits the video clock from the burned-in OSD seconds; updates recording.json. Returns the clock."""
    rec_dir, doc = timing.load_recording(rec_dir)
    video = rec_dir / doc.get("video", "video.mkv")
    arrival = (doc.get("arrival") or {}).get("offset")
    if arrival is None:
        reports = read_arrival(rec_dir / "arrival.csv")
        arrival = timing.arrival_offset(reports)
        if arrival is None:
            raise CameraError("recording has no arrival timing (arrival.csv) to anchor the clock")
        doc["arrival"] = dict(offset=round(arrival, 6), reports=len(reports), file="arrival.csv",
                              method="min(host receipt - video time) over ffmpeg progress (recovered)")
        doc.pop("status", None)
    info = media.probe(video)
    duration = info.get("duration") or 0.0
    region_px = media.osd_region_px(info["width"], info["height"], region)
    windows = [(0.0, min(window_s, duration))]
    if duration > 3 * window_s:
        windows.append((duration - window_s, window_s))
    fits = []
    for start, length in windows:
        counts = media.osd_change_counts(video, region_px, start, length)
        keys = media.keyframe_times(video, start, length)
        ticks = timing.detect_ticks(counts, pixels=region_px[2] * region_px[3], duration_s=length, keyframes=keys)
        fit = timing.tick_phase(ticks, min_support=max(3, int(0.5 * length)))
        fits.append(dict(start=round(start, 3), seconds=round(length, 3), frames=len(counts) + 1,
                         ticks=len(ticks), fit=None if fit is None else dict(
                             phase=round(fit.phase, 4), support=fit.support, spread_s=round(fit.spread_s, 4))))
    good = [f for f in fits if f["fit"]]
    if not good:
        clock = dict(doc.get("clock") or {})
        found = sum(f["ticks"] for f in fits)
        expected = sum(int(f["seconds"]) for f in fits)
        reason = (f"OSD seconds ticks irregular ({found} found in {expected} s; camera moved or overlay stalled?)"
                  if found >= expected // 2 else
                  f"OSD seconds ticks not found ({found} in {expected} s; is the camera's date overlay on, or "
                  f"has the overlay layout changed? see --osd-region)")
        clock.update(osd_windows=fits, calibration_error=reason + "; clock stays arrival-based (nominal latency)")
        doc["clock"] = clock
        _write(rec_dir, doc)
        raise CameraError(clock["calibration_error"])
    phase = good[0]["fit"]["phase"]
    offset, latency = timing.solve_offset(arrival, phase, info.get("fps"))
    drift = None
    if len(good) == 2:
        drift = round(timing._circ(good[1]["fit"]["phase"] - phase), 4)
    clock = dict(offset=round(offset, 6), method="osd", latency_s=round(latency, 4),
                 uncertainty_s=round(max(0.05, 1.5 / (info.get("fps") or 30.0)), 3), osd_region_px=region_px,
                 osd_windows=fits, drift_end_minus_start_s=drift)
    if latency > 0.95:
        clock["warning"] = "capture latency near 1 s: whole-second choice may be off by 1 s"
    if drift is not None and abs(drift) > 0.05:
        clock["warning"] = f"video clock drifts {drift:+.3f} s over the recording; times late in it are less exact"
    doc["clock"] = clock
    _write(rec_dir, doc)
    return clock


def read_arrival(path: Path) -> list[tuple[float, float]]:
    if not path.is_file():
        return []
    out = []
    for line in path.read_text().splitlines()[1:]:
        try:
            h, m = line.split(",")
            out.append((float(h), float(m)))
        except ValueError:
            continue
    return out


def _write(rec_dir: Path, doc: dict[str, Any]) -> None:
    tmp = rec_dir / "recording.json.tmp"
    tmp.write_text(json.dumps(doc, indent=1) + "\n")
    os.replace(tmp, rec_dir / "recording.json")

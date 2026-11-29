"""`hop camera`: the test-area camera (UniFi Protect "Project Camera") for agents.

    ./hop camera status                         # camera, stream shares, OSD clock overlay
    ./hop camera snapshot --width 1280          # JPEG now -> output/camera/snapshots/
    ./hop camera record --seconds 60 --label stand-test
    ./hop camera frames REC --every 1           # frames + one captioned contact sheet
    ./hop camera frames REC --events            # one frame per run event/marker/note (needs telemetry)
    ./hop camera sync REC --jsonl run.jsonl     # timeline CSVs + subtitled MP4 aligned to telemetry

REC is a recording directory from `record` (or `hop link watch --camera`). If
REC contains telemetry.jsonl it is used automatically. Everything is written
under ignored output/ by default: images show the home, so never commit, upload
or publish them. Exit status: 0 ok, 1 failure, 2 usage, 130 interrupted.
"""
from __future__ import annotations

import argparse
import csv
import json
import signal
import sys
import textwrap
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from . import media, timing
from .protect import QUALITIES, CameraError, ProjectCamera, redact

STATE_NAMES = {0: "Idle", 1: "TippingUp", 2: "Balancing", 3: "ReturningArms", 4: "Lowering"}


def _emit(args: argparse.Namespace, data: dict[str, Any], text: str) -> None:
    print(json.dumps(data, default=str) if getattr(args, "json", False) else text)


def _local(host_time: float) -> str:
    return datetime.fromtimestamp(host_time).strftime("%H:%M:%S.%f")[:-3]


# ---------------------------------------------------------------------------
def cmd_status(args: argparse.Namespace) -> int:
    st = ProjectCamera().status()
    shares = ", ".join(f"{q} {'on' if on else 'off'}" for q, on in st["stream_shares"].items())
    _emit(args, st, f"camera   {st['camera']['name']} ({st['camera']['type']})  {st['camera']['state']}\n"
                    f"protect  {st['protect_host']}  version {st['protect_version']}\n"
                    f"streams  {shares}\n"
                    f"osd      date overlay {'on (clock calibration available)' if st['osd_date_enabled'] else 'OFF: recordings fall back to nominal latency'}")
    return 0


def cmd_snapshot(args: argparse.Namespace) -> int:
    r = ProjectCamera().snapshot(args.output, width=args.width, high_quality=not args.low)
    _emit(args, r, f"saved {r['path']} ({r['width']}x{r['height']}, {r['bytes']} bytes) at {_local(r['received_host_time'])}")
    return 0


def cmd_record(args: argparse.Namespace) -> int:
    def interrupt(*_: object) -> None:
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    rec = ProjectCamera().record(args.output, quality=args.quality, label=args.label, audio=args.audio,
                                 calibrate=not args.no_calibrate, max_seconds=args.max_seconds)
    rec.start()
    if not args.json:
        print(f"recording {rec.camera.info.name} ({args.quality}) -> {rec.dir}"
              + (f" for {args.seconds:g} s" if args.seconds else "; Ctrl-C to stop"), file=sys.stderr, flush=True)
    end = time.monotonic() + args.seconds if args.seconds else None
    last = time.monotonic()
    try:
        while rec.running and (end is None or time.monotonic() < end):
            time.sleep(0.2)
            if not args.json and time.monotonic() - last >= 10:
                last = time.monotonic()
                print(f"  {rec.video_time:.0f} s recorded", file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        pass
    ended_early = not rec.running
    doc = rec.stop()
    clock = doc.get("clock") or {}
    data = dict(ok=not ended_early or bool(doc.get("stream", {}).get("duration")), dir=str(rec.dir),
                duration_s=(doc.get("stream") or {}).get("duration"), clock=clock,
                stream_ended_early=ended_early)
    text = (f"saved {rec.dir}/video.mkv ({data['duration_s'] or 0:.1f} s)\n"
            f"clock    {clock.get('method')}  offset {clock.get('offset')}  latency {clock.get('latency_s')} s  "
            f"±{clock.get('uncertainty_s')} s" + (f"\nwarning  {clock['warning']}" if clock.get("warning") else "")
            + (f"\nwarning  {clock['calibration_error']}" if clock.get("calibration_error") else "")
            + ("\nwarning  the stream ended before the recorder was stopped (ffmpeg exited)" if ended_early else ""))
    _emit(args, data, text)
    return 0 if data["ok"] else 1


def cmd_calibrate(args: argparse.Namespace) -> int:
    from .recorder import calibrate
    region = tuple(float(v) for v in args.osd_region.split(",")) if args.osd_region else None
    if region is not None and len(region) != 4:
        raise ValueError("--osd-region needs x,y,w,h")
    clock = calibrate(args.recording, region=region)
    _emit(args, dict(ok=True, clock=clock), f"clock osd: offset {clock['offset']}  latency {clock['latency_s']} s  "
                                            f"±{clock['uncertainty_s']} s" + (f"\nwarning  {clock['warning']}" if clock.get("warning") else ""))
    return 0


# ---------------------------------------------------------------------------
def _load(args: argparse.Namespace) -> tuple[Path, dict[str, Any], timing.VideoClock, timing.Telemetry | None]:
    rec_dir, doc = timing.load_recording(args.recording)
    clock = timing.VideoClock.from_recording(doc)
    jsonl = getattr(args, "jsonl", None) or (rec_dir / "telemetry.jsonl" if (rec_dir / "telemetry.jsonl").exists() else None)
    tel = timing.load_jsonl(jsonl) if jsonl else None
    if tel is not None:
        for note in doc.get("notes") or []:
            tel.events.append(dict(kind="note", host_time=note["host_time"], text=note["text"]))
        tel.events.sort(key=lambda d: d["host_time"])
    return rec_dir, doc, clock, tel


def _event_label(e: dict[str, Any]) -> str:
    if e.get("kind") == "note":
        return f"note: {e.get('text')}"
    if e.get("kind") == "event":
        extra = f" {e['marker']}" if e.get("event") == "marker" else ""
        return f"{e.get('event')}{extra}" + (f" {e['text']!r}" if e.get("text") else "")
    if e.get("kind") == "rc_state":
        return f"rc {e.get('source')} ({e.get('reason')})"
    return str(e.get("kind"))


def _telemetry_line(tel: timing.Telemetry | None, host: float) -> str:
    if tel is None:
        return ""
    s = timing.nearest(tel.samples, host, key="robot_time", max_gap=0.06)
    if s is not None:
        d = s.get("sample") or {}
        state = STATE_NAMES.get(d.get("state"), d.get("state"))
        return (f"run {s['run']} t {d.get('t_ms', 0) / 1000:.2f}s {state}  roll {d.get('roll') or 0:.1f}°  "
                f"rate {d.get('roll_rate') or 0:.0f}°/s  vel {d.get('motor_vel') or 0:.1f}")
    st = timing.nearest(tel.statuses, host, max_gap=0.6)
    if st is not None:
        return f"{st.get('balance_state_name')}  tilt {st.get('tilt', 0):.1f}°  rate {st.get('rate', 0):.0f}°/s"
    return "(no telemetry)"


def _merge_picks(picks: list[tuple[float, str]], within: float = 0.02) -> list[tuple[float, str]]:
    """One frame for picks closer than `within` seconds; their distinct labels are joined."""
    groups: list[tuple[float, list[str]]] = []
    for t, why in picks:
        if not groups or t - groups[-1][0] >= within:
            groups.append((t, []))
        if why and why not in groups[-1][1]:
            groups[-1][1].append(why)
    return [(t, "; ".join(labels)) for t, labels in groups]


def cmd_frames(args: argparse.Namespace) -> int:
    rec_dir, doc, clock, tel = _load(args)
    video = rec_dir / doc.get("video", "video.mkv")
    duration = media.probe(video).get("duration") or 0.0
    start = timing.parse_time(args.start, clock, tel=tel, run=args.run) if args.start else 0.0
    stop = timing.parse_time(args.end, clock, tel=tel, run=args.run) if args.end else duration
    picks: list[tuple[float, str]] = []
    for spec in args.at or []:
        picks.append((timing.parse_time(spec, clock, tel=tel, run=args.run), spec))
    if args.events:
        if tel is None:
            raise CameraError("--events needs telemetry (--jsonl, or telemetry.jsonl in the recording)")
        for e in tel.events:
            if e.get("kind") in ("event", "note", "rc_state"):
                picks.append((clock.video(e["host_time"]), _event_label(e)))
    if args.every or not picks:
        step = args.every or max(0.5, (stop - start) / 12)
        t = start
        while t <= stop - 0.02:
            picks.append((t, ""))
            t += step
    picks = _merge_picks(sorted((p for p in picks if 0 <= p[0] <= duration), key=lambda p: p[0]))
    if len(picks) > args.max:
        raise CameraError(f"{len(picks)} frames requested; narrow --start/--end, raise --every or pass --max")
    if not picks:
        raise CameraError(f"no requested time falls inside the video (0-{duration:.1f} s)")
    out = Path(args.output) if args.output else rec_dir / "frames" / time.strftime("%Y%m%dT%H%M%S")
    frames = []
    for i, (vt, why) in enumerate(picks):
        host = clock.host(vt)
        path = media.extract_frame(video, vt, out / f"f{i:03d}_v{vt:08.3f}.jpg", width=args.width)
        wrapped = textwrap.wrap(why, max(24, int((args.width or 480) / 8.5))) if why else []
        caption = "\n".join(x for x in (f"v {vt:.2f}s  {_local(host)}", _telemetry_line(tel, host), *wrapped) if x)
        frames.append(dict(path=str(path), video_time=round(vt, 3), host_time=round(host, 3), caption=caption))
    sheet = None
    if not args.no_sheet:
        title = (f"{doc.get('camera', {}).get('name', 'camera')}  {rec_dir.name}  clock {clock.method} "
                 f"±{clock.uncertainty_s:.2f}s")
        sheet = str(media.contact_sheet([(Path(f["path"]), f["caption"]) for f in frames], out / "sheet.jpg",
                                        columns=args.columns, title=title))
    _emit(args, dict(ok=True, dir=str(out), sheet=sheet, frames=frames),
          "\n".join([f"{f['path']}  {f['caption'].splitlines()[0]}" for f in frames] + ([f"sheet {sheet}"] if sheet else [])))
    return 0


# ---------------------------------------------------------------------------
def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    cols: list[str] = []
    for r in rows:
        for k in r:
            if k not in cols:
                cols.append(k)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)


def cmd_sync(args: argparse.Namespace) -> int:
    rec_dir, doc, clock, tel = _load(args)
    if tel is None:
        raise CameraError("sync needs telemetry: --jsonl FILE (from `hop link watch --jsonl` or JsonlRecorder)")
    video = rec_dir / doc.get("video", "video.mkv")
    info = media.probe(video)
    duration, fps = info.get("duration") or 0.0, info.get("fps") or 30.0
    out = Path(args.output) if args.output else rec_dir / "sync"
    out.mkdir(parents=True, exist_ok=True)

    def vt(host: float) -> float:
        return round(clock.video(host), 4)

    samples = []
    for s in tel.samples:
        row = dict(video_time=vt(s["robot_time"]), frame=round(clock.video(s["robot_time"]) * fps), run=s["run"],
                   index=s.get("index"), robot_host_time=s["robot_time"], received_host_time=s["host_time"])
        row.update({k: v for k, v in (s.get("sample") or {}).items() if not isinstance(v, (dict, list))})
        samples.append(row)
    statuses = [dict(video_time=vt(s["host_time"]), **{k: v for k, v in s.items() if k != "kind" and not isinstance(v, (dict, list))})
                for s in tel.statuses]
    events = [dict(video_time=vt(e["host_time"]), host_time=e["host_time"], local_time=_local(e["host_time"]),
                   kind=e.get("kind"), label=_event_label(e)) for e in tel.events]
    if samples:
        _write_csv(out / "samples.csv", samples)
    if statuses:
        _write_csv(out / "status.csv", statuses)
    _write_csv(out / "events.csv", events or [dict(video_time="", host_time="", local_time="", kind="", label="")])

    bal_run = None
    if args.bal:
        bal_run = timing.bal_run_offset(tel, Path(args.bal).read_bytes())
        if bal_run is None:
            raise CameraError(f"{args.bal}: no live samples in the telemetry match this saved run")
        bal_run.update(bal=str(args.bal), video_time_of_t0=vt(bal_run["robot_offset"]),
                       mapping="video_time = t_ms / 1000 + video_time_of_t0")

    cues = []
    step = args.cue_seconds
    t = 0.0
    while t < duration:
        host = clock.host(t)
        recent = [e for e in tel.events if 0 <= host - e["host_time"] < 1.5]
        lines = [f"{_local(host)}  v {t:.1f}s", _telemetry_line(tel, host)] + [_event_label(e) for e in recent[-2:]]
        cues.append((t, min(t + step, duration), "\n".join(x for x in lines if x)))
        t += step
    srt = media.write_srt(cues, out / "telemetry.srt")
    annotated = None
    if not args.no_video:
        annotated = str(media.mux_subtitles(video, srt, out / "annotated.mp4"))

    runs = [dict(r, video_start=vt(r["start_host_time"]), video_end=vt(r["end_host_time"])) for r in tel.runs]
    t0 = tel.start
    summary = dict(ok=True, dir=str(out), video=str(video), video_duration_s=duration, clock=dict(
        method=clock.method, offset=clock.offset, latency_s=clock.latency_s, uncertainty_s=clock.uncertainty_s),
        telemetry=dict(samples=len(samples), statuses=len(statuses), events=len(events),
                       first_video_time=None if t0 is None else vt(t0)),
        runs=runs, bal=bal_run, events=events, annotated=annotated,
        files=sorted(p.name for p in out.iterdir()))
    (out / "sync.json").write_text(json.dumps(summary, indent=1, default=str) + "\n")
    lines = [f"wrote {out}/ ({', '.join(summary['files'])})",
             f"clock {clock.method} ±{clock.uncertainty_s:.2f} s; video {duration:.1f} s"]
    for r in runs:
        lines.append(f"run {r['run']}: video {r['video_start']:.2f}-{r['video_end']:.2f} s "
                     f"({r['samples']} samples, t_ms {r['first_t_ms']:.0f}-{r['last_t_ms']:.0f})")
    if bal_run:
        lines.append(f"bal: run {bal_run['run']} ({bal_run['matched_records']} records matched); "
                     f"video_time = t_ms/1000 + {bal_run['video_time_of_t0']:.3f}")
    for e in events[:args.max_events]:
        lines.append(f"  v {e['video_time']:8.2f}  {e['local_time']}  {e['label']}")
    if len(events) > args.max_events:
        lines.append(f"  ... {len(events) - args.max_events} more in events.csv")
    _emit(args, summary, "\n".join(lines))
    return 0


# ---------------------------------------------------------------------------
def cmd_stream_share(args: argparse.Namespace) -> int:
    cam = ProjectCamera()
    if args.action == "status":
        shares = cam.client.stream_urls(cam.info.id)
        state = {q: bool(shares.get(q)) for q in QUALITIES if q in shares}
        _emit(args, dict(ok=True, stream_shares=state), "  ".join(f"{q} {'on' if v else 'off'}" for q, v in state.items()))
        return 0
    if not args.confirm:
        raise CameraError("stream-share enable/disable changes UniFi Protect configuration; it needs authorization "
                          "for the task. Re-run with --confirm once authorized.")
    qualities = [q.strip() for q in args.qualities.split(",") if q.strip()]
    if any(q not in QUALITIES for q in qualities):
        raise CameraError(f"qualities must be from {', '.join(QUALITIES)}")
    if args.action == "enable":
        cam.client.enable_streams(cam.info.id, qualities)
    else:
        cam.client.disable_streams(cam.info.id, qualities)
    shares = cam.client.stream_urls(cam.info.id)
    state = {q: bool(shares.get(q)) for q in QUALITIES if q in shares}
    _emit(args, dict(ok=True, stream_shares=state), f"{args.action}d {','.join(qualities)}: "
          + "  ".join(f"{q} {'on' if v else 'off'}" for q, v in state.items()))
    return 0


# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="hop camera", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True, metavar="COMMAND")
    js = argparse.ArgumentParser(add_help=False)
    js.add_argument("--json", action="store_true", help="one machine-readable JSON object")

    c = sub.add_parser("status", parents=[js], help="camera state, stream shares and OSD overlay")
    c.set_defaults(func=cmd_status)

    c = sub.add_parser("snapshot", parents=[js], help="save a JPEG now (default 4K; --width to shrink)")
    c.add_argument("-o", "--output", type=Path, help="JPEG path (default output/camera/snapshots/<UTC>Z.jpg)")
    c.add_argument("--width", type=int, help="resize to this width (1280 is plenty for an agent to look at)")
    c.add_argument("--low", action="store_true", help="ask Protect for its standard rather than high-quality snapshot")
    c.set_defaults(func=cmd_snapshot)

    c = sub.add_parser("record", parents=[js], help="record the stream with host-clock timing")
    c.add_argument("-o", "--output", type=Path, help="new directory (default output/camera/<UTC>Z_<label>/)")
    c.add_argument("--seconds", type=float, help="stop after N seconds (default: Ctrl-C / SIGTERM)")
    c.add_argument("--max-seconds", type=float, default=3600, help="hard stop backstop (default 3600)")
    c.add_argument("--quality", choices=("medium", "high"), default="medium",
                   help="medium = 1280x720 HEVC 30 fps (default); high = 4K")
    c.add_argument("--label", help="short name appended to the directory")
    c.add_argument("--audio", action="store_true", help="also record the camera microphone (off by default)")
    c.add_argument("--no-calibrate", action="store_true", help="skip the OSD clock fit at the end")
    c.set_defaults(func=cmd_record)

    c = sub.add_parser("calibrate", parents=[js], help="(re)fit a recording's clock from the camera's OSD seconds")
    c.add_argument("recording", type=Path)
    c.add_argument("--osd-region", help="x,y,w,h box around the OSD seconds digits (pixels, or fractions <= 1)")
    c.set_defaults(func=cmd_calibrate)

    c = sub.add_parser("frames", parents=[js], help="extract frames and a captioned contact sheet",
                       description="Times: 12.5 or v12.5 (video s), 1795910263.2 (Unix host time), 18:57:43.2 or "
                                   "ISO (local), ms4520 (robot t_ms of the last run, or --run N).")
    c.add_argument("recording", type=Path)
    c.add_argument("--at", nargs="+", help="specific times (see above)")
    c.add_argument("--every", type=float, help="one frame every N seconds between --start and --end")
    c.add_argument("--start", help="window start (default video start)")
    c.add_argument("--end", help="window end (default video end)")
    c.add_argument("--events", action="store_true", help="one frame per run event, marker, rc change and note")
    c.add_argument("--jsonl", type=Path, help="telemetry for captions (default REC/telemetry.jsonl if present)")
    c.add_argument("--run", type=int, help="run number for ms<t_ms> times (default the last run)")
    c.add_argument("--width", type=int, default=480, help="frame width (default 480)")
    c.add_argument("--columns", type=int, default=4)
    c.add_argument("--max", type=int, default=48, help="refuse more frames than this (default 48)")
    c.add_argument("--no-sheet", action="store_true")
    c.add_argument("-o", "--output", type=Path, help="directory (default REC/frames/<local time>/)")
    c.set_defaults(func=cmd_frames)

    c = sub.add_parser("sync", parents=[js], help="align telemetry to the video: CSVs, events, subtitled MP4")
    c.add_argument("recording", type=Path)
    c.add_argument("--jsonl", type=Path, help="telemetry JSONL (default REC/telemetry.jsonl)")
    c.add_argument("--bal", type=Path, help="saved run (.bal) of a run in the JSONL: report its t_ms -> video mapping")
    c.add_argument("--cue-seconds", type=float, default=0.2, help="subtitle update interval (default 0.2)")
    c.add_argument("--no-video", action="store_true", help="skip annotated.mp4")
    c.add_argument("--max-events", type=int, default=40)
    c.add_argument("-o", "--output", type=Path, help="directory (default REC/sync/)")
    c.set_defaults(func=cmd_sync)

    c = sub.add_parser("stream-share", parents=[js], help="RTSPS share state; enable/disable changes Protect config")
    c.add_argument("action", nargs="?", default="status", choices=("status", "enable", "disable"))
    c.add_argument("--qualities", default="high,medium")
    c.add_argument("--confirm", action="store_true", help="required for enable/disable (authorized tasks only)")
    c.set_defaults(func=cmd_stream_share)
    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args) or 0)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except (CameraError, OSError, ValueError, RuntimeError) as exc:
        message = redact(str(exc))
        if getattr(args, "json", False):
            print(json.dumps(dict(ok=False, error=message, type=type(exc).__name__)))
        else:
            print(f"error: {message}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

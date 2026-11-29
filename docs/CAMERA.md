# Test-area camera

A UniFi Protect camera named **Project Camera** watches the robot's test floor.
`./hop camera` and `hoptools.camera` let an agent look at the robot while it
sends commands, record video during a trial, and line every video frame up with
robot telemetry on one clock. Code: `hoptools/camera/`; tests:
`tests/test_camera.py`.

```sh
./hop camera status                              # camera, stream shares, OSD clock overlay
./hop camera snapshot --width 1280               # what does the floor look like right now?
./hop link watch --live --camera --seconds 60    # telemetry + video into one directory
./hop camera sync output/camera/<dir>            # align: CSVs, events, subtitled MP4
./hop camera frames output/camera/<dir> --events # one captioned contact sheet to read
```

## Rules

- **Private images.** Frames show Austin's home and sometimes people. Keep them
  under ignored `output/` (the default) or, when worth retaining, the private
  `artifacts/` tree. Never commit, push, upload, publish or attach them to an
  issue, PR, artifact or message. Evidence READMEs cite a recording by local
  path and SHA-256, not by including it.
- **This camera only.** The API key can read every camera on the console. The
  tools only open the camera named `Project Camera`. Set `HOP_CAMERA_NAME` only
  if that camera is renamed. Do not look at other cameras.
- **Audio stays off** (`--audio` exists but needs a reason and Austin's OK).
- **Looking is not permission to move.** Camera tools never command the robot.
  Motion still needs task authorization and a person at the robot
  ([agent testing](AGENT_TESTING.md), [balance testing](BALANCE_TESTING.md)).
- **Protect configuration is a device change.** Stream-share enable/disable,
  camera settings, the OSD overlay and camera aim need task authorization.
  `./hop camera stream-share enable|disable` refuses without `--confirm`.
- **Secrets.** Never print the API key or an RTSPS URL (the URL embeds an
  access token). The tools redact URLs from errors and never store them; the
  URL is visible only in the local process list while ffmpeg records.

## Setup

| Item | Value |
| --- | --- |
| Console | `192.168.1.1` (UniFi OS, Protect 7.3.74), override with `HOP_PROTECT_HOST` |
| Camera | `Project Camera`, UVC G6 Instant, date/name OSD on (top-left) |
| API key | `HOP_PROTECT_API_KEY`, else the file in `HOP_PROTECT_API_KEY_FILE`, else `.secrets/protect_api_key` in the project root. Linked worktrees find the root file by searching parent directories, so do not copy it. `.secrets/` is in `.gitignore` and the local `.git/info/exclude`. |
| Stream shares | RTSPS `high` and `medium` enabled on 2026-11-28 with Austin's approval (`./hop camera stream-share` shows state) |
| Tools | `ffmpeg`/`ffprobe` on PATH (Homebrew ffmpeg 9.0.1 verified); Pillow from `.venv` |
| TLS | The console certificate is self-signed (`CN=unifi.local`). API and stream traffic is encrypted but not verified (LAN only). |

The Protect Integration API (`/proxy/protect/integration/v1`, header
`X-API-KEY`) exposes camera state, JPEG snapshots and RTSPS shares. It does
**not** export recorded footage to an API key, so trial video exists only if
an agent recorded it at the time. A person can still export Protect's own
recordings from the Protect app.

## What you get

| Source | Detail | Timing |
| --- | --- | --- |
| `snapshot` | 3840×2160 JPEG, 0.7–1.0 s per request; `--width 1280` to shrink | Only the request/receipt host time; frame age unknown (≤ ~1 s). Do not use for sync. |
| `record --quality medium` (default) | 1280×720 HEVC 30 fps, ~2.9 MB/min | Calibrated, ±0.05 s |
| `record --quality high` | 3840×2160 HEVC 30 fps, ~39 MB/min | Calibrated, ±0.05 s |

Capture-to-host latency measured 0.365–0.425 s across eight OSD-calibrated
recordings on 2026-11-28 (seven medium, one high).

## Recording

```sh
./hop camera record --seconds 90 --label arm-sweep   # or Ctrl-C / SIGTERM to stop
./hop link watch --live --camera                     # watch + record until Ctrl-C
```

From Python, wrap the trial (this is the `AGENT_TESTING` experiment plus video):

```python
from hoptools.camera import ProjectCamera
from hoptools.link import RobotLink, VirtualTransmitter
from hoptools.link.record import JsonlRecorder

cam = ProjectCamera()
cam.snapshot("output/camera/before.jpg", width=1280)          # look first
with RobotLink(None) as link:
    link.connect()
    link.stream(status_hz=10, live=True)
    with cam.record(label="stand-test") as rec, \
         JsonlRecorder(link, rec.dir / "telemetry.jsonl"), VirtualTransmitter(link) as tx:
        tx.take_control(); tx.arm()
        rec.note("stand_up sent")          # host-timed note; shows in sync and frames output
        tx.stand_up()
        ...
    link.download_log(rec.dir / "run.bal")
# then: ./hop camera sync <rec.dir> --bal <rec.dir>/run.bal
```

A recording directory (default `output/camera/<UTC>Z_<label>/`) holds:

| File | Content |
| --- | --- |
| `video.mkv` | The camera's own HEVC stream, copied without re-encoding. Matroska stays readable if the recorder dies. |
| `recording.json` | Camera, quality, start/stop host times, `notes`, `stream` (probe), `arrival`, `clock` |
| `arrival.csv` | Host receipt time vs. video time for every ffmpeg progress report (written live) |
| `telemetry.jsonl` | Present when written by `link watch --camera` or your script; used automatically |

`ffmpeg` runs behind a bash lifeline. If the recorder is killed (even with
`kill -9`), ffmpeg finalizes the file and exits. `--max-seconds` (default 3600)
is a hard backstop. If `recording.json` still says `"status": "recording…"`,
the recorder died. Run `./hop camera calibrate DIR` to finish it.
QuickTime does not open `.mkv`. Use `sync`'s `annotated.mp4`, or remux:
`ffmpeg -i video.mkv -c copy -tag:v hvc1 video.mp4`.

## One clock

Everything maps to **host time**: Unix seconds on this Mac's NTP clock, the
same `host_time` that `JsonlRecorder` writes. `recording.json` gives
`host_time = video_time + clock.offset`.

- **Video.** The camera burns its console-synced clock into each frame. At the
  end of a recording, `calibrate` finds the frames where the seconds digit
  changes (a binarized crop of the digits, keyframe flicker excluded). Their
  phase is the true second boundary to within a frame. The earliest host
  arrival of each video time (from `arrival.csv`) picks the whole second,
  because capture comes 0.05–1.05 s before arrival. `clock.method` is `osd`
  (±0.05 s). It is `arrival_nominal_latency` (arrival − 0.40 s, ±0.1 s) if the
  OSD fit fails, with `clock.calibration_error` explaining why. Recordings
  longer than 90 s fit both ends and report `drift_end_minus_start_s`.
- **Robot telemetry.** Live samples carry run-relative `t_ms`. Per run,
  `robot_offset = min(host_time − t_ms/1000)` (the least-delayed Bluetooth
  arrival), so `host_time = t_ms/1000 + robot_offset`. That still includes
  the smallest BLE delay, typically ≤ 30 ms. A `.bal` download of the same run
  has the same records. `sync --bal` matches them byte-for-byte to find the
  run and reports `video_time = t_ms/1000 + video_time_of_t0`.
- **Status lines and events** have only a receipt `host_time`, which runs up
  to one Bluetooth delay late.

Verified 2026-11-28 against a live 25 s recording. Frames taken 60 ms either
side of computed whole seconds showed the camera's OSD second flip within
±60 ms in every case (about one frame). An emulator trial then matched
all 228 `.bal` records to the JSONL run.

## Looking at a trial

```sh
./hop camera sync DIR [--jsonl FILE] [--bal FILE]      # DIR/sync/
./hop camera frames DIR --events                       # a frame per event, marker, rc change, note
./hop camera frames DIR --every 0.5 --start ms2000 --end ms6000   # robot t_ms window (last run)
./hop camera frames DIR --at 18:57:43.2 1795910263.5 v12.4 --width 1280 --no-sheet
```

`frames` times accept: video seconds (`12.5`, `v12.5`), Unix host time
(`1795910263.2`), local time (`18:57:43.2` or ISO), and robot `ms<t_ms>`
(`--run N`, default last run). Each frame's caption shows video time, local
time, the nearest live sample (state, roll, rate, velocity) or status line,
and the event that selected it. The `sheet.jpg` contact sheet is the cheapest
way for an agent to see a whole trial. `--max` (default 48) guards against
huge requests.

`sync` writes:

| File | Use |
| --- | --- |
| `sync.json` | Clock, runs with video start/end, `.bal` mapping, all events with video times |
| `samples.csv` | Every live sample: `video_time`, `frame`, run, robot and receipt host times, all decoded fields |
| `status.csv`, `events.csv` | Status lines; run events, markers, rc changes and recording notes |
| `telemetry.srt` | 5 Hz subtitles: local time, state/roll/rate, recent events |
| `annotated.mp4` | Original video plus that subtitle track (QuickTime, VLC); no re-encode |

## Troubleshooting

- `no RTSPS 'medium' stream share`: someone disabled it. Re-enabling is a
  Protect change (`stream-share enable --confirm`, authorized tasks only).
- `API key rejected`: the key was revoked or rotated. Ask Austin for a new key.
- `OSD seconds ticks irregular`: the camera was moving or the overlay stalled.
  The clock stays arrival-based (±0.1 s). `OSD seconds ticks not found`: the
  date overlay is off or its layout changed. Re-measure the digit box
  (`--osd-region x,y,w,h` on `calibrate`; the measured boxes are in
  `hoptools/camera/media.py`).
- `no video … within 20 s`: console unreachable or stream down. Check
  `./hop camera status`.
- Disk: medium is ~170 MB/hour, high ~2.3 GB/hour. Prune `output/camera/`.

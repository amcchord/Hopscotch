"""ffmpeg/ffprobe and Pillow helpers: probing, OSD clock ticks, frame grabs, contact sheets, subtitles."""
from __future__ import annotations

import io
import json
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any, Iterable

from .protect import CameraError, redact

# Pixel box (x, y, w, h) around the seconds digits of the Protect OSD ("2026-11-28  06:57:42 PM
# Project Camera", top-left), measured 2026-11-28 per stream size: the OSD does not scale with
# resolution. Other sizes scale the 720p box. Override with --osd-region if the overlay changes.
OSD_SECONDS_REGIONS = {(1280, 720): (194, 4, 30, 24), (3840, 2160): (546, 12, 98, 60)}
OSD_THRESHOLD = 160                      # white OSD text vs. the dark translucent box
_BINARIZE = bytes(1 if v >= OSD_THRESHOLD else 0 for v in range(256))


def tool(name: str) -> str:
    path = shutil.which(name)
    if not path:
        raise CameraError(f"{name} not found on PATH (macOS: brew install ffmpeg)")
    return path


def ffmpeg_version() -> str:
    out = subprocess.run([tool("ffmpeg"), "-hide_banner", "-version"], capture_output=True, text=True).stdout
    return out.splitlines()[0] if out else "?"


def _run(cmd: list[str], *, text: bool = True, timeout: float | None = None) -> subprocess.CompletedProcess:
    proc = subprocess.run(cmd, capture_output=True, text=text, timeout=timeout)
    if proc.returncode != 0:
        err = proc.stderr if text else proc.stderr.decode("utf-8", "replace")
        raise CameraError(f"{Path(cmd[0]).name} failed ({proc.returncode}): {redact(err.strip())[-600:]}")
    return proc


def probe(video: Path | str) -> dict[str, Any]:
    out = _run([tool("ffprobe"), "-v", "error", "-select_streams", "v:0", "-show_entries",
                "stream=codec_name,width,height,avg_frame_rate,r_frame_rate:format=duration,start_time",
                "-of", "json", str(video)]).stdout
    d = json.loads(out)
    s = (d.get("streams") or [{}])[0]
    fmt = d.get("format") or {}

    def rate(text: str | None) -> float | None:
        try:
            num, den = (text or "0/0").split("/")
            return float(num) / float(den) if float(den) else None
        except ValueError:
            return None
    return dict(codec=s.get("codec_name"), width=s.get("width"), height=s.get("height"),
                fps=rate(s.get("avg_frame_rate")) or rate(s.get("r_frame_rate")),
                duration=float(fmt["duration"]) if fmt.get("duration") not in (None, "N/A") else None,
                start_time=float(fmt.get("start_time") or 0.0))


def keyframe_times(video: Path | str, start: float = 0.0, duration: float | None = None) -> list[float]:
    cmd = [tool("ffprobe"), "-v", "error", "-select_streams", "v:0", "-show_entries", "packet=pts_time,flags",
           "-of", "csv=p=0"]
    if start or duration:
        cmd += ["-read_intervals", f"{start}%{'+' + str(duration) if duration else ''}"]
    keys = []
    for line in _run(cmd + [str(video)]).stdout.splitlines():
        parts = line.split(",")
        if len(parts) >= 2 and "K" in parts[1] and parts[0] not in ("", "N/A"):
            keys.append(float(parts[0]))
    return keys


def osd_region_px(width: int, height: int, region: tuple[float, ...] | None = None) -> tuple[int, int, int, int]:
    """The OSD seconds box in pixels: `region` (pixels, or fractions if all <= 1), else the measured table."""
    if region:
        if max(region) <= 1.0:
            x, y, w, h = region
            return (round(x * width), round(y * height), max(4, round(w * width)), max(4, round(h * height)))
        return tuple(int(v) for v in region)    # type: ignore[return-value]
    if (width, height) in OSD_SECONDS_REGIONS:
        return OSD_SECONDS_REGIONS[(width, height)]
    x, y, w, h = OSD_SECONDS_REGIONS[(1280, 720)]
    sx, sy = width / 1280, height / 720
    return (round(x * sx), round(y * sy), max(4, round(w * sx)), max(4, round(h * sy)))


_PTS = re.compile(r"pts_time:\s*([-0-9.]+)")


def osd_change_counts(video: Path | str, region_px: tuple[int, int, int, int], start: float = 0.0,
                      duration: float = 30.0) -> list[tuple[float, int]]:
    """[(video_time, changed_pixels)] of the binarized OSD seconds crop vs. the previous frame."""
    x, y, w, h = region_px
    cmd = [tool("ffmpeg"), "-hide_banner", "-nostdin", "-loglevel", "info", "-copyts"]
    if start > 0:
        cmd += ["-ss", f"{start:.3f}"]
    cmd += ["-t", f"{duration:.3f}", "-i", str(video), "-map", "0:v:0", "-an", "-fps_mode", "passthrough",
            "-vf", f"crop={w}:{h}:{x}:{y},format=gray,showinfo", "-f", "rawvideo", "pipe:1"]
    proc = subprocess.run(cmd, capture_output=True)
    if proc.returncode != 0:
        raise CameraError(f"ffmpeg OSD decode failed: {redact(proc.stderr.decode('utf-8', 'replace'))[-400:]}")
    pts = [float(m) for m in _PTS.findall(proc.stderr.decode("utf-8", "replace"))]
    size = w * h
    frames = [proc.stdout[i:i + size] for i in range(0, len(proc.stdout) - size + 1, size)]
    n = min(len(pts), len(frames))
    counts: list[tuple[float, int]] = []
    prev = None
    for i in range(n):
        cur = int.from_bytes(frames[i].translate(_BINARIZE), "big")
        if prev is not None:
            counts.append((pts[i], (cur ^ prev).bit_count()))
        prev = cur
    return counts


def extract_frame(video: Path | str, video_time: float, out: Path | str, *, width: int | None = None) -> Path:
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    vf = ["-vf", f"scale={width}:-2"] if width else []
    _run([tool("ffmpeg"), "-hide_banner", "-nostdin", "-loglevel", "error", "-ss", f"{max(0.0, video_time):.3f}",
          "-i", str(video), "-frames:v", "1", *vf, "-q:v", "3", "-y", str(out)])
    if not out.exists():
        raise CameraError(f"no frame at video time {video_time:.3f} s (beyond the end?)")
    return out


def jpeg_size(data: bytes) -> tuple[int, int]:
    from PIL import Image
    with Image.open(io.BytesIO(data)) as im:
        return im.size


def resize_jpeg(data: bytes, width: int, quality: int = 85) -> tuple[bytes, tuple[int, int]]:
    from PIL import Image
    with Image.open(io.BytesIO(data)) as im:
        if im.width > width:
            im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
        buf = io.BytesIO()
        im.convert("RGB").save(buf, "JPEG", quality=quality)
        return buf.getvalue(), im.size


def contact_sheet(frames: list[tuple[Path, str]], out: Path | str, *, columns: int = 4, title: str = "") -> Path:
    """Grid of (image, caption) tiles with captions under each; one image an agent can read at once."""
    from PIL import Image, ImageDraw, ImageFont

    if not frames:
        raise CameraError("no frames for a contact sheet")
    tiles = [Image.open(p).convert("RGB") for p, _ in frames]
    tw = max(t.width for t in tiles)
    th = max(t.height for t in tiles)
    try:
        font = ImageFont.load_default(size=max(12, tw // 34))
    except TypeError:                                   # Pillow < 10.1
        font = ImageFont.load_default()
    line_h = int(font.size * 1.25) if hasattr(font, "size") else 14
    max_lines = max(len(c.splitlines()) or 1 for _, c in frames)
    cap_h = line_h * max_lines + 8
    title_h = line_h + 10 if title else 0
    cols = max(1, min(columns, len(tiles)))
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * tw + (cols + 1) * 4, title_h + rows * (th + cap_h) + (rows + 1) * 4), "white")
    draw = ImageDraw.Draw(sheet)
    if title:
        draw.text((6, 4), title, fill="black", font=font)
    for i, (tile, (_, caption)) in enumerate(zip(tiles, frames)):
        r, c = divmod(i, cols)
        x0 = 4 + c * (tw + 4)
        y0 = title_h + 4 + r * (th + cap_h + 4)
        sheet.paste(tile, (x0, y0))
        for j, line in enumerate(caption.splitlines()):
            draw.text((x0 + 2, y0 + th + 3 + j * line_h), line, fill="black", font=font)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out, "JPEG", quality=85)
    for t in tiles:
        t.close()
    return out


def srt_time(seconds: float) -> str:
    ms = max(0, round(seconds * 1000))
    h, ms = divmod(ms, 3_600_000)
    m, ms = divmod(ms, 60_000)
    s, ms = divmod(ms, 1000)
    return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"


def write_srt(cues: Iterable[tuple[float, float, str]], out: Path | str) -> Path:
    out = Path(out)
    lines = []
    for i, (a, b, text) in enumerate(cues, 1):
        lines += [str(i), f"{srt_time(a)} --> {srt_time(b)}", text, ""]
    out.write_text("\n".join(lines))
    return out


def mux_subtitles(video: Path | str, srt: Path | str, out: Path | str) -> Path:
    """MP4 with the original video stream (no re-encode) plus a telemetry subtitle track (QuickTime/VLC)."""
    out = Path(out)
    info = probe(video)
    tag = ["-tag:v", "hvc1"] if info.get("codec") == "hevc" else []
    _run([tool("ffmpeg"), "-hide_banner", "-nostdin", "-loglevel", "error", "-i", str(video), "-i", str(srt),
          "-map", "0:v:0", "-map", "1:0", "-c:v", "copy", *tag, "-c:s", "mov_text",
          "-metadata:s:s:0", "language=eng", "-metadata:s:s:0", "title=Hopscotch telemetry", "-y", str(out)])
    return out

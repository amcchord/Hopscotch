"""Record live link telemetry to JSON Lines while agent code runs.

    with JsonlRecorder(link, "output/trial.jsonl"):
        link.stream(status_hz=10, live=True)
        ...                                     # stand up, drive, mark ...

One object per line, each with "kind" and "host_time" (Unix seconds):
"sample" (index, decoded `sample`, exact 240-byte record as `raw` hex),
"status" (Status.to_dict()), "event" (run events), "rc_state", "bridge".
Lines are written on the link reader thread; the file is never overwritten.
"""
from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Any, IO

from . import protocol as P
from .client import LiveSample, RobotLink, rc_state_dict, run_event_dict


def status_json(status: P.Status, received: float | None = None) -> dict[str, Any]:
    return dict(kind="status", host_time=round(received if received is not None else time.time(), 6),
                **status.to_dict())


class JsonlRecorder:
    """Appends telemetry from a RobotLink to a new JSONL file via queue callbacks."""

    def __init__(self, link: RobotLink, path: Path | str, *, samples: bool = True, status: bool = True,
                 events: bool = True, rc: bool = True):
        self.link = link
        self.path = Path(path)
        self._flags = dict(samples=samples, status=status, events=events, rc=rc)
        self._lock = threading.Lock()
        self._file: IO[str] | None = None
        self.lines = 0

    def _write(self, obj: dict[str, Any]) -> None:
        line = json.dumps(obj, separators=(",", ":"), default=str)
        with self._lock:
            if self._file is not None:
                self._file.write(line + "\n")
                self.lines += 1

    def _sample(self, s: LiveSample) -> None:
        self._write(s.to_json())

    def _status(self, s: P.Status) -> None:
        self._write(status_json(s))

    def _event(self, e: P.RunEvent) -> None:
        self._write(run_event_dict(e, time.time()))

    def _rc(self, r: P.RcState) -> None:
        self._write(dict(kind="rc_state", host_time=round(time.time(), 6), **rc_state_dict(r)))

    def _bridge(self, kind: str, event: dict) -> None:
        self._write(dict(kind="bridge", host_time=round(time.time(), 6), event=event))

    def start(self) -> "JsonlRecorder":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("x", buffering=1)
        if self._flags["samples"]:
            self.link.live.add_callback(self._sample)
        if self._flags["status"]:
            self.link.statuses.add_callback(self._status)
        if self._flags["events"]:
            self.link.events.add_callback(self._event)
            self.link.add_session_listener(self._bridge)
        if self._flags["rc"]:
            self.link.rc_states.add_callback(self._rc)
        return self

    def stop(self) -> None:
        self.link.live.remove_callback(self._sample)
        self.link.statuses.remove_callback(self._status)
        self.link.events.remove_callback(self._event)
        self.link.rc_states.remove_callback(self._rc)
        self.link.remove_session_listener(self._bridge)
        with self._lock:
            if self._file is not None:
                self._file.close()
                self._file = None

    def __enter__(self) -> "JsonlRecorder":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()
